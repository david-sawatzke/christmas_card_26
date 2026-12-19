//! Output switch and minimum VBUS limit.

pub mod usbpd;

use core::sync::atomic::{AtomicBool, Ordering};

use ch32_hal as hal;
use hal::gpio::{Level, Output};
use hal::{Peri, pac, peripherals};

// The card itself is powered from VBUS.
// TODO we might be able to go down to ~4V? Let's test on HW
pub const MV_MIN: u16 = 5000;

pub static POWER: Power = Power {
    on: AtomicBool::new(false),
};

pub struct Power {
    on: AtomicBool,
}

impl Power {
    pub fn init(&self, pin: Peri<'static, peripherals::PB4>) {
        // Use direct register access later on
        core::mem::forget(Output::new(pin, Level::Low, Default::default()));
    }

    pub fn is_enabled(&self) -> bool {
        self.on.load(Ordering::Relaxed)
    }

    pub fn enable(&self) {
        pac::GPIOB.bshr().write(|w| w.set_bs(4, true));
        self.on.store(true, Ordering::Relaxed);
    }

    pub fn disable(&self) {
        pac::GPIOB.bshr().write(|w| w.set_br(4, true));
        self.on.store(false, Ordering::Relaxed);
    }
}
