use core::cell::Cell;

use ch32_hal::{
    self as hal, Peri,
    interrupt::InterruptExt,
    pac::{self, timer::vals::Urs},
    peripherals,
    timer::low_level::Timer,
};
use critical_section::Mutex;
use embassy_time_driver::{Driver, time_driver_impl};
use qingke_rt::interrupt;

// System timebase: embassy-time tick on TIM3
const TIMER_CLK_HZ: u32 = 48_000_000;
const TICK_HZ: u32 = 10_000;
const TICK_CYCLES: u16 = (TIMER_CLK_HZ / TICK_HZ) as u16;

time_driver_impl!(static TIME_DRIVER: TimeDriver = TimeDriver {
    now: Mutex::new(Cell::new(0)),
});

#[derive(Debug)]
pub(super) struct TimeDriver {
    now: Mutex<Cell<u64>>,
}

impl TimeDriver {
    pub(super) fn advance(&self) {
        critical_section::with(|cs| {
            let now_box = self.now.borrow(cs);

            let now = now_box.get() + 1;
            now_box.set(now);
        });
    }
}

impl Driver for TimeDriver {
    fn now(&self) -> u64 {
        critical_section::with(|cs| self.now.borrow(cs).get())
    }

    fn schedule_wake(&self, _at: u64, _waker: &core::task::Waker) {}
}

pub(super) fn time_driver() -> &'static TimeDriver {
    &TIME_DRIVER
}

#[interrupt]
fn TIM3() {
    if pac::TIM3.intfr().read().uif() {
        pac::TIM3.intfr().modify(|w| w.set_uif(false));
        time_driver().advance();
    }
}

pub fn init_timebase(tim3: Peri<'static, peripherals::TIM3>) {
    pac::RCC.apb1pcenr().modify(|w| w.set_tim3en(true));
    let tim3 = Timer::new(tim3);
    tim3.regs_basic().atrlr().write_value(TICK_CYCLES - 1);
    tim3.regs_basic().dmaintenr().write(|r| r.set_uie(true));
    tim3.regs_gp16().ctlr1().write(|w| {
        w.set_arpe(true);
        w.set_urs(Urs::COUNTERONLY); // Interrupt only on overflow
        w.set_cen(true);
    });
    core::mem::forget(tim3);
    // Low priority, so the matrix pre-empts this
    hal::interrupt::TIM3.set_priority(hal::interrupt::Priority::P8);
    unsafe {
        hal::interrupt::TIM3.enable();
    }
}
