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
    tripped: AtomicBool::new(false),
};

pub struct Power {
    on: AtomicBool,
    tripped: AtomicBool,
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

    pub fn auto_off(&self) {
        if self.is_enabled() {
            self.disable();
            self.tripped.store(true, Ordering::Relaxed);
        }
    }

    pub fn take_tripped(&self) -> bool {
        let tripped = self.tripped.load(Ordering::Relaxed);
        self.tripped.store(false, Ordering::Relaxed);
        tripped
    }
}
