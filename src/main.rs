#![no_std]
#![no_main]

pub mod apps;
mod builtins;
mod drivers;
mod util;

use crate::util::ws2812::FilteredWs2812;
use ch32_hal as hal;
use ch32_hal::usbpd::UsbPdPhy;
use drivers::{logging, nfc, pioc::Pioc, usbpd};
use embassy_executor::Spawner;
use embassy_futures::join;
use embassy_futures::select::{Either3, select3};
use embassy_time::{Duration, Ticker, Timer};
use embassy_usb::Builder;
use embassy_usb::class::cdc_acm::device::{CdcAcmClass, Config as CdcAcmConfig, State};
use embassy_usb::driver::EndpointError;
use hal::Peri;
use hal::gpio::{Level, Output};
use hal::interrupt::InterruptExt;
use hal::println;
use hal::usb::EndpointDataBuffer64;
use hal::usbfs::{Driver, Instance};
use hal::{bind_interrupts, peripherals};

use drivers::{
    buttons::{self},
    matrix::{self},
};
type MutexType = CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;

bind_interrupts!(struct Irqs {
    USBFS => hal::usbfs::InterruptHandler<peripherals::USBFS>;
});

const MAIN_NFC_URI: &str = "https://fs-ei.de/de/xmas_card/";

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

    let mut ws2812 = drivers::ws2812::Ws2812::new(p.PA7, p.SPI1, p.DMA1_CH3);
    let mut filt_ws2812 = FilteredWs2812::new(&mut ws2812);

    let mut pin = Output::new(p.PB12, Level::Low, Default::default());
    let mut pioc = Pioc::new(hal::pac::PIOC);
    let mut nfc_tag = nfc::NfcTag::new(&mut pioc);

    let voltage_request = Signal::<MutexType, u32>::new();

    let pd_fut = usbpd::pd_engine(p.USBPD, p.PC14, p.PC15, &voltage_request);
    let nfc_fut = async {
        let mut pd_rx = usbpd::PD_STATUS.receiver().unwrap();
        // Let's leave a short startup delay *always* so we can still connect over the debug pins in this window, before the PIOC takes them over
        Timer::after_millis(1500).await;
        // Disable SWIO to support NFC
        hal::debug::release_swd_pins();

        let initial = pd_rx.try_get().unwrap_or(usbpd::PdStatus::Negotiating);
        let pd_text = usbpd::format_pd_summary(&initial);

        // Initialize NFC Type 2 Tag emulation via PIOC with target URL
        let nfc_init_ok = nfc_tag
            .init(
                None,
                &[
                    nfc::NdefRecord::Uri(MAIN_NFC_URI),
                    nfc::NdefRecord::Text(pd_text.as_str()),
                ],
            )
            .is_ok();
        // log::info!("NFC init ok={} text='{}'", nfc_init_ok, pd_text.as_str());
        if nfc_init_ok {
            unsafe {
                hal::interrupt::PIOC.enable();
            }
        }

        let mut ticker = Ticker::every(Duration::from_millis(500));
        loop {
            match select3(
                pd_rx.changed(),
                nfc::wait_for_written_text(parse_voltage_mv),
                ticker.next(),
            )
            .await
            {
                Either3::First(status) => {
                    let pd_text = usbpd::format_pd_summary(&status);
                    let ok = nfc_tag
                        .set_ndef(&[
                            nfc::NdefRecord::Uri(MAIN_NFC_URI),
                            nfc::NdefRecord::Text(pd_text.as_str()),
                        ])
                        .is_ok();
                    // log::info!("NFC updated: '{}' ok={}", pd_text.as_str(), ok);
                }
                Either3::Second(Some(mv)) => {
                    // log::info!("NFC requesting {} mV via PD", mv);
                    voltage_request.signal(mv);
                }
                Either3::Second(None) => {
                    // log::info!("NFC write ignored");
                }
                Either3::Third(()) => {
                    pin.toggle();
                }
            }
        }
    };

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
    // let log_fut = embassy_usb_logger::with_class!(1024, log::LevelFilter::Info, logger_class);
    let mut usb = builder.build();

    let usb_fut = usb.run();

    // Enable MOSFET
    let mut psu_en = Output::new(p.PB4, Level::Low, Default::default());

    // OpAmp & ADC
    // Unlock CMP registers
    hal::pac::OPA.opa_key().write(|w| w.set_opa_key(0x45670123));
    hal::pac::OPA.opa_key().write(|w| w.set_opa_key(0xCDEF89AB));

    // Set PB3 as analog input, recommended for OpAmp input
    use hal::adc::AdcChannel;
    // TODO PS3 needs to be an analog input, but isn't an ADC input, so this trick doesn't work
    // let _pb3 = AdcChannel::<hal::peripherals::ADC1>::degrade_adc(p.PB3);

    // Configure OPA2
    hal::pac::OPA.ctlr1().write(|w| {
        w.set_en2(true);
        w.set_mode2(true); // PA2 output
        w.set_psel2(0b01); // PB3 input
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
            // log::info!("ADC val: {} {} {}mA", start_val, val, current_ma);
        }
    };

    join::join4(usb_fut, pd_fut, nfc_fut, adc_fut).await;
}

struct Disconnected;

impl From<EndpointError> for Disconnected {
    fn from(val: EndpointError) -> Self {
        match val {
            EndpointError::BufferOverflow => panic!("Buffer overflow"),
            _ => Disconnected,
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
fn panic(_info: &core::panic::PanicInfo) -> ! {
    // ~4 kB
    // if let Some(loc) = info.location() {
    //     log::error!("Panic {}:{}", loc.file(), loc.line());
    // } else {
    //     log::error!("Panic");
    // }
    loop {}
}

/// Let's not exceed these voltages (otherwise our LDO might be fried)
pub const MIN_PD_REQUEST_MV: u32 = 5000;
pub const MAX_PD_REQUEST_MV: u32 = 5600;

/// Parse a text string as a USB-PD request in millivolts
/// Accepts optional whitespace
pub fn parse_voltage_mv(text: &str) -> Option<u32> {
    let digits = text.trim_ascii();

    if !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }

    digits
        .parse::<u32>()
        .ok()
        .filter(|mv| (MIN_PD_REQUEST_MV..=MAX_PD_REQUEST_MV).contains(mv))
}
