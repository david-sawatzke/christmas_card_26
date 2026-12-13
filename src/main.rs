#![no_std]
#![no_main]

pub mod apps;
mod builtins;
mod drivers;
mod util;

use crate::apps::{games, main};
use crate::util::ws2812::FilteredWs2812;
use ch32_hal as hal;
use ch32_hal::usbpd::UsbPdPhy;
use drivers::{logging, nfc, pioc::Pioc, usbpd};
use embassy_executor::Spawner;
use embassy_futures::join;
use embassy_futures::select::{Either, select};
use embassy_time::Timer;
use hal::Peri;
use hal::gpio::{Level, Output};
use hal::interrupt::InterruptExt;
use hal::println;

use drivers::{
    buttons::{self},
    matrix::{self},
};
type MutexType = CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;

const MAIN_NFC_URI: &str = "https://fs-ei.de/de/xmas_card/";

#[qingke_rt::interrupt]
fn PIOC() {
    nfc::handle_pioc_interrupt();
}

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(_spawner: Spawner) {
    let mut cfg = hal::Config::default();
    cfg.rcc = hal::rcc::Config::SYSCLK_FREQ_48MHZ_HSI;
    let p = hal::init(cfg);

    // Debug logging backend — uncomment at most one (or comment all out to disable):
    // logging::init_usart(p.USART1, p.PB10, log::LevelFilter::Info);
    // logging::init_sdi(log::LevelFilter::Info); // Note: not compatible with NFC

    hal::interrupt::TIM1_UP.set_priority(hal::interrupt::Priority::P8);

    let led = matrix::Pins::new(
        p.PB12, p.PB11, p.PB10, p.PB9, p.PB8, p.PB7, p.PB6, p.PA3, p.PA2, p.PA0,
    );
    drivers::timer_init(led, p.TIM1, p.TIM2);

    let mut ws2812 = drivers::ws2812::Ws2812::new(p.PA7, p.SPI1, p.DMA1_CH3);
    let mut filt_ws2812 = FilteredWs2812::new(&mut ws2812);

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

        loop {
            match select(
                pd_rx.changed(),
                nfc::wait_for_written_text(parse_voltage_mv),
            )
            .await
            {
                Either::First(status) => {
                    let pd_text = usbpd::format_pd_summary(&status);
                    let ok = nfc_tag
                        .set_ndef(&[
                            nfc::NdefRecord::Uri(MAIN_NFC_URI),
                            nfc::NdefRecord::Text(pd_text.as_str()),
                        ])
                        .is_ok();
                    // log::info!("NFC updated: '{}' ok={}", pd_text.as_str(), ok);
                }
                Either::Second(Some(mv)) => {
                    // log::info!("NFC requesting {} mV via PD", mv);
                    voltage_request.signal(mv);
                }
                Either::Second(None) => {
                    // log::info!("NFC write ignored");
                }
            }
        }
    };

    // USB composite device (CDC-ACM + HID). Runs entirely from its interrupt
    drivers::usb::init(p.PC17, p.PC16);
    // Log over USB after it has been initialized
    logging::init_usb(log::LevelFilter::Info);

    log::info!("Xmas Card 26 booted!");

    // Enable MOSFET
    let mut psu_en = Output::new(p.PB4, Level::Low, Default::default());

    // Analog stuff: Current measurement, power measurement and buttons
    drivers::analog::init(p.ADC1, p.PA4, p.PC0, p.PA5, p.PA6, p.PB0, p.PB1);

    psu_en.set_high();
    let adc_fut = drivers::analog::run();

    join::join4(
        pd_fut,
        nfc_fut,
        adc_fut,
        async {
            loop {
                main::run(&mut filt_ws2812).await;
                games::run(&mut filt_ws2812).await;
            }
        },
    )
    .await;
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
