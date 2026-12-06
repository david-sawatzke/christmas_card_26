#![no_std]
#![no_main]

mod drivers;
mod logging;
mod nfc;
mod pioc;
mod usbpd;
mod util;

use ch32_hal as hal;
use ch32_hal::usbpd::UsbPdPhy;
use embassy_executor::Spawner;
use embassy_futures::join;
use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Ticker};
use embassy_usb::Builder;
use embassy_usb::class::cdc_acm::device::{CdcAcmClass, Config as CdcAcmConfig, State};
use embassy_usb::driver::EndpointError;
use hal::Peri;
use hal::gpio::{AnyPin, Level, Output, Pin};
use hal::interrupt::InterruptExt;
use hal::println;
use hal::usb::EndpointDataBuffer64;
use hal::usbfs::{Driver, Instance};
use hal::{bind_interrupts, peripherals};
use pioc::Pioc;

type MutexType = CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;

bind_interrupts!(struct Irqs {
    USBFS => hal::usbfs::InterruptHandler<peripherals::USBFS>;
});

#[qingke_rt::interrupt]
fn PIOC() {
    nfc::handle_pioc_interrupt();
}

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(spawner: Spawner) {
    let mut cfg = hal::Config::default();
    cfg.rcc = hal::rcc::Config::SYSCLK_FREQ_48MHZ_HSI;
    let p = hal::init(cfg);
    let mut delay = hal::delay::Delay;

    // Debug logging backend — uncomment at most one (or comment all out to disable):
    logging::init_usart(p.USART1, p.PB10, log::LevelFilter::Info);
    // logging::init_sdi(log::LevelFilter::Info); // Note: not compatible with NFC
    // logging::init_usb(spawner, p.USBFS, p.PC17, p.PC16, log::LevelFilter::Info);
    let _ = &spawner;

    let mut pin = Output::new(p.PB12, Level::Low, Default::default());
    let mut pioc = Pioc::new(hal::pac::PIOC);
    let mut nfc_tag = nfc::NfcTag::new(&mut pioc);

    let voltage_request = Signal::<MutexType, u32>::new();
    //let capabilities = Mutex::<MutexType, _>::new(None);

    //let pd_fut = usbpd::pd_engine(p.USBPD, p.PC14, p.PC15, &voltage_request, &capabilities);
    delay.delay_ms(1000);
    // Disable SWIO to support NFC
    hal::debug::release_swd_pins();
    //hal::println!("Hello from ch32-hal!");

    // Initialize NFC Type 2 Tag emulation via PIOC with target URL
    let nfc_init_ok = nfc_tag
        .init(None, nfc::NdefRecord::Uri("https://fs-ei.de/de/xmas_card/"))
        .is_ok();
    if nfc_init_ok {
        unsafe {
            hal::interrupt::PIOC.enable();
        }
    }

    let mut ep_buffers: [EndpointDataBuffer64; 8] =
        core::array::from_fn(|_| EndpointDataBuffer64::default());
    let driver = Driver::new(p.USBFS, p.PC17, p.PC16, &mut ep_buffers);

    let mut config = embassy_usb::Config::new(0xc0de, 0xcafe);
    config.manufacturer = Some("ch32-rs");
    config.product = Some("CH32X035 USB serial");
    config.serial_number = Some("12345678");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    config.device_class = 0x02;
    config.device_sub_class = 0x02;
    config.device_protocol = 0x00;
    config.composite_with_iads = false;

    let mut config_descriptor = [0; 256];
    let mut bos_descriptor = [0; 256];
    let mut control_buf = [0; 64];
    let mut state = State::new();
    let mut logger_state = State::new();

    let mut builder = Builder::new(
        driver,
        config,
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut [],
        &mut control_buf,
    );
    // Create classes on the builder.
    let mut class = CdcAcmClass::new(&mut builder, &mut state, CdcAcmConfig::new());

    let mut logger_class = CdcAcmClass::new(&mut builder, &mut logger_state, CdcAcmConfig::new());
    let log_fut = embassy_usb_logger::with_class!(1024, log::LevelFilter::Info, logger_class);
    let mut usb = builder.build();

    let usb_fut = usb.run();
    let nfc_fut = async {
        if !nfc_init_ok {
            log::error!("NFC tag init failed: NDEF payload exceeds storage");
        }
        let mut ticker = Ticker::every(Duration::from_millis(500));
        let mut half_secs: u32 = 0;
        loop {
            match select(nfc::NFC_WRITE_EVENTS.receive(), ticker.next()).await {
                Either::First(nfc::NfcEvent::BlockWritten { block, data }) => {
                    log::info!("NFC Block {} written: {:02x?}", block, data);
                }
                Either::Second(()) => {
                    pin.toggle();
                    if half_secs % 2 == 0 {
                        let s = pioc.read_stats();
                        log::info!(
                            "PIOC boot={} done={} tx={} cmd=0x{:02x} cfg=0x{:02x} fll={}/{} bp=436+{}.{:03} W={}",
                            s.boot_cnt,
                            s.rx_done_cnt,
                            s.tx_cnt,
                            s.last_cmd,
                            s.sys_cfg,
                            u8::from(s.fll_coarse_locked),
                            u8::from(s.fll_fine_locked),
                            s.bit_int,
                            s.bit_period_milli(),
                            s.pause_w
                        );
                    }
                    half_secs = half_secs.wrapping_add(1);
                }
            }
        }
    };

    let echo_fut = async {
        loop {
            class.wait_connection().await;
            let _ = echo(&mut class).await;
        }
    };

    // Enable MOSFET
    let mut psu_en = Output::new(p.PA4, Level::Low, Default::default());

    // OpAmp & ADC
    // Unlock CMP registers
    hal::pac::OPA.opa_key().write(|w| w.set_opa_key(0x45670123));
    hal::pac::OPA.opa_key().write(|w| w.set_opa_key(0xCDEF89AB));

    // Set PA7 as analog input, recommended for OpAmp input
    use hal::adc::AdcChannel;
    let _pa7 = AdcChannel::<hal::peripherals::ADC1>::degrade_adc(p.PA7);

    // Configure OPA2
    hal::pac::OPA.ctlr1().write(|w| {
        w.set_en2(true);
        w.set_mode2(true); // PA2 output
        w.set_psel2(0); // PA7 input
        w.set_fb_en2(true); // Enable internal feedback resistor
        w.set_nsel2(0b101); // With 16x amplification
        w.set_opa_lock(true); // And lock it again
    });
    // Divide clock by 8, as max clock is 8 MHz ⇒ 48 / 8  = 6
    let adc_config = hal::adc::Config {
        clkdiv: 0b111,
        channel_count: 1,
    };
    let mut adc = hal::adc::Adc::new(p.ADC1, adc_config);
    let mut adc_pin = p.PA2;

    // Read the idle value to determine our initial offset

    delay.delay_ms(1000);
    let start_val = adc
        .convert(&mut adc_pin, hal::adc::SampleTime::CYCLES11)
        .saturating_sub(5);

    psu_en.set_high();
    let adc_fut = async {
        let mut ticker = Ticker::every(Duration::from_millis(500));
        loop {
            ticker.next().await;
            let val = adc.convert(&mut adc_pin, hal::adc::SampleTime::CYCLES11);
            // 12-bit , 16x gain, 0.030 Ω:
            //   U = val / 4095 * 3.3V
            //   I = U / (16 * 0.03 Ω) = val * 6875 / 4095 = val * 1.679 mA
            // OpAmp contains an offset of ≈27 units
            let current_ma = ((val - start_val) as u32 * 168) / 100;
            log::info!("ADC val: {} {} {}mA", start_val, val, current_ma);
        }
    };

    //
    join::join5(usb_fut, echo_fut, log_fut, nfc_fut, adc_fut).await;
}

struct Disconnected;

impl From<EndpointError> for Disconnected {
    fn from(val: EndpointError) -> Self {
        match val {
            EndpointError::BufferOverflow => panic!("Buffer overflow"),
            EndpointError::Disabled => Disconnected,
        }
    }
}

async fn echo<'d, T: Instance + 'd, const NR_EP: usize, const SIZE: usize>(
    class: &mut CdcAcmClass<'d, Driver<'d, T, NR_EP, SIZE>>,
) -> Result<(), Disconnected> {
    let mut buf = [0; 64];
    loop {
        let n = class.read_packet(&mut buf).await?;
        class.write_packet(&buf[..n]).await?;
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    if let Some(loc) = info.location() {
        log::error!("Panic {}:{}", loc.file(), loc.line());
    } else {
        log::error!("Panic");
    }
    loop {}
}
