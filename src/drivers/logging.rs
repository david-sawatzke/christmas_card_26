use core::fmt::Write as _;

use ch32_hal as hal;
use hal::{Peri, peripherals};

#[allow(dead_code)]
struct UsartWriter;

impl core::fmt::Write for UsartWriter {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let usart = hal::pac::USART1;
        for &b in s.as_bytes() {
            while !usart.statr().read().txe() {}
            usart.datar().write(|w| w.set_dr(b as u16));
        }
        Ok(())
    }
}

#[allow(dead_code)]
struct UsartLogger;

impl log::Log for UsartLogger {
    fn enabled(&self, _metadata: &log::Metadata) -> bool {
        true
    }

    fn log(&self, record: &log::Record) {
        let _ = write!(UsartWriter, "[{}] {}\r\n", record.level(), record.args());
    }

    fn flush(&self) {}
}

#[allow(dead_code)]
pub fn init_usart(
    usart: Peri<'static, peripherals::USART1>,
    tx: Peri<'static, peripherals::PB10>,
    level: log::LevelFilter,
) {
    static LOGGER: UsartLogger = UsartLogger;
    let tx = hal::usart::UartTx::new_blocking::<0>(usart, tx, Default::default()).unwrap();
    // Now that it's configured, keep it that way
    core::mem::forget(tx);
    unsafe {
        let _ = log::set_logger_racy(&LOGGER).map(|()| log::set_max_level_racy(level));
    }
}

#[allow(dead_code)]
struct SdiLogger;

impl log::Log for SdiLogger {
    fn enabled(&self, _metadata: &log::Metadata) -> bool {
        true
    }

    fn log(&self, record: &log::Record) {
        let _ = hal::debug::write_fmt_lossy(format_args!("[{}] {}", record.level(), record.args()));
    }

    fn flush(&self) {}
}

#[allow(dead_code)]
pub fn init_sdi(level: log::LevelFilter) {
    static LOGGER: SdiLogger = SdiLogger;
    hal::debug::SDIPrint::enable();
    unsafe {
        let _ = log::set_logger_racy(&LOGGER).map(|()| log::set_max_level_racy(level));
    }
}

#[allow(dead_code)]
struct CdcLogger;

impl log::Log for CdcLogger {
    fn enabled(&self, _metadata: &log::Metadata) -> bool {
        true
    }

    fn log(&self, record: &log::Record) {
        let _ = write!(
            crate::drivers::usb::cdc::Writer,
            "[{}] {}\r\n",
            record.level(),
            record.args()
        );
    }

    fn flush(&self) {}
}

/// USB CDC-ACM log backend.
///
/// Requires `drivers::usb::init` (which starts the console) to have run
/// first. Output is dropped while the host is not attached or reading.
#[allow(dead_code)]
pub fn init_usb(level: log::LevelFilter) {
    static LOGGER: CdcLogger = CdcLogger;
    unsafe {
        let _ = log::set_logger_racy(&LOGGER).map(|()| log::set_max_level_racy(level));
    }
}
