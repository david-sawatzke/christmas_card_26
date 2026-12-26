#![no_std]
#![no_main]

pub mod apps;
mod builtins;
mod drivers;
mod util;

use crate::apps::{eyes, main, menu};
use crate::util::ws2812::FilteredWs2812;
use ch32_hal as hal;
use drivers::{logging, matrix, nfc, pioc::Pioc, power, power::usbpd};
use embassy_futures::{block_on, join};
use embassy_time::Timer;
use hal::interrupt::InterruptExt;

const MAIN_NFC_URI: &str = "https://fs-ei.de/de/xmas_card/";

#[qingke_rt::interrupt]
fn PIOC() {
    nfc::handle_pioc_interrupt();
}

#[qingke_rt::entry]
fn main() -> ! {
    let mut cfg = hal::Config::default();
    cfg.rcc = hal::rcc::Config::SYSCLK_FREQ_48MHZ_HSI;
    let p = hal::init(cfg);

    // Keeps the output off, until enabled
    power::POWER.init(p.PB4);

    // Debug logging backend — uncomment at most one (or comment all out to disable):
    // logging::init_usart(p.USART1, p.PB10, log::LevelFilter::Info);
    // logging::init_sdi(log::LevelFilter::Info); // Note: not compatible with NFC

    drivers::init_timebase(p.TIM3);

    let mut ws2812 = drivers::ws2812::Ws2812::new(p.PA7, p.SPI1, p.DMA1_CH3);
    let mut filt_ws2812 = FilteredWs2812::new(&mut ws2812);

    let mut pioc = Pioc::new(hal::pac::PIOC);
    let mut nfc_tag = nfc::NfcTag::new(&mut pioc);

    let pd_fut = usbpd::USBPD.pd_engine(p.USBPD, p.PC14, p.PC15);
    let nfc_fut = async {
        // Let's leave a short startup delay *always* so we can still connect over the debug pins in this window, before the PIOC takes them over
        Timer::after_millis(1500).await;
        // Disable SWIO to support NFC
        hal::debug::release_swd_pins();

        let mut pd_buf = [0u8; 75];
        let pd_text = usbpd::USBPD.format_summary(&mut pd_buf);

        // Initialize NFC Type 2 Tag emulation via PIOC with target URL
        let nfc_init_ok = nfc_tag
            .init(
                None,
                &[
                    nfc::NdefRecord::Uri(MAIN_NFC_URI),
                    nfc::NdefRecord::Text(pd_text),
                ],
            )
            .is_ok()
            // If not, fall back
            || nfc_tag
                .init(None, &[nfc::NdefRecord::Uri(MAIN_NFC_URI)])
                .is_ok();
        // log::info!("NFC init ok={} text='{}'", nfc_init_ok, pd_text.as_str());
        if nfc_init_ok {
            hal::interrupt::PIOC.set_priority(hal::interrupt::Priority::P0);
            unsafe {
                hal::interrupt::PIOC.enable();
            }
        }

        loop {
            usbpd::USBPD.status_changed().await;
            let pd_text = usbpd::USBPD.format_summary(&mut pd_buf);
            let _ = nfc_tag.set_ndef(&[
                nfc::NdefRecord::Uri(MAIN_NFC_URI),
                nfc::NdefRecord::Text(pd_text),
            ]);
        }
    };

    // USB composite device (CDC-ACM + HID). Runs entirely from its interrupt
    drivers::usb::init(p.PC17, p.PC16);
    // Log over USB after it has been initialized
    logging::init_usb(log::LevelFilter::Info);

    log::info!("Xmas Card 26 booted!");

    // Analog stuff: Current measurement, power measurement and buttons
    let mut analog = drivers::analog::init(p.ADC1, p.PA4, p.PC0, p.PA5, p.PA6, p.PB0, p.PB1);
    let adc_fut = analog.run();

    // Set up the matrix after everything has been configured, otherwise we'd
    // need to be careful with CFG changes
    let led = matrix::Pins::new(
        p.PB12, p.PB11, p.PB10, p.PB9, p.PB8, p.PB7, p.PB6, p.PA3, p.PA2, p.PA0,
    );
    drivers::MATRIX_DMA.init(led, p.TIM1);

    block_on(async {
        join::join5(pd_fut, nfc_fut, adc_fut, eyes::blink(), async {
            loop {
                main::run(&mut filt_ws2812).await;
                menu::run(&mut filt_ws2812).await;
            }
        })
        .await;
    });

    loop {}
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
