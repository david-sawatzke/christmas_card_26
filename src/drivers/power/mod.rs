//! Output switch and minimum VBUS limit.

pub mod usbpd;

use core::sync::atomic::{AtomicBool, Ordering};

use ch32_hal as hal;
use hal::gpio::{Level, Output};
use hal::{Peri, pac, peripherals};

// The card itself is powered from VBUS.
// TODO we might be able to go down to ~4V? Let's test on HW
pub const MV_MIN: u16 = 5000;

static ON: AtomicBool = AtomicBool::new(false);
static TRIPPED: AtomicBool = AtomicBool::new(false);

pub fn init(pin: Peri<'static, peripherals::PB4>) {
    // Use direct register access later on
    core::mem::forget(Output::new(pin, Level::Low, Default::default()));
}

pub fn is_enabled() -> bool {
    ON.load(Ordering::Relaxed)
}

pub fn enable() {
    pac::GPIOB.bshr().write(|w| w.set_bs(4, true));
    ON.store(true, Ordering::Relaxed);
}

pub fn disable() {
    pac::GPIOB.bshr().write(|w| w.set_br(4, true));
    ON.store(false, Ordering::Relaxed);
}

pub fn auto_off() {
    if is_enabled() {
        disable();
        TRIPPED.store(true, Ordering::Relaxed);
    }
}

pub fn take_tripped() -> bool {
    let tripped = TRIPPED.load(Ordering::Relaxed);
    TRIPPED.store(false, Ordering::Relaxed);
    tripped
}
