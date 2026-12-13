pub mod matrix;
mod time;

use core::{mem::MaybeUninit, primitive::u16};

use crate::drivers::timer::matrix::Matrix;
use ch32_hal::{
    self as hal, Peri,
    interrupt::InterruptExt,
    pac::{
        self,
        gpio::vals::{Cnf, Mode},
        timer::vals::{Cms, Dir, Ocm, Urs},
    },
    peripherals,
    timer::{Channel, low_level::Timer},
};
use qingke_rt::interrupt;

const CYCLES: u16 = 4800;

const _: () = assert!(CYCLES >= matrix::PWM_MAX);

static mut TIMER_DRIVER: MaybeUninit<TimerDriver> = MaybeUninit::uninit();

#[derive(Debug, Eq, PartialEq, Clone, Copy)]
enum AltGroup {
    Pos,
    Neg,
}

//
// Timer usage
//
// ## TIM1
// |  MAP  |  CH1  |  CH1N |  CH2   |  CH2N |  CH3   |  CH3N |  CH4   |
// |-------|-------|-------|------- |-------|--------|-------|--------|
// |  000  |  PB9  |  PB6  |  PB10  |  PB7  |  PB11  |  PB8  |  PC16  |
// |  001  |  PB9  |  PA7  |  PB10  |  PB0  |  PB11  |  PB1  |  PC16  |
// |**010**|**PB9**|**PB6**|**PB10**|**PB7**|**PB11**|**PB8**|**PB12**|
// |  011  |  PC0  |  PC5  |  PC1   |  PC6  |  PC2   |  PC7  |  PC3   |
// |  100  |   -   |   -   |   -    |   -   |  PC14  |   -   |   -    |
//
// ## TIM2
// |  MAP  |  CH1  |  CH1N |  CH2  |  CH2N |  CH3  |  CH3N |  CH4  |
// |-------|-------|-------|-------|-------|-------|-------|-------|
// |**000**|**PA0**|  PA21 |  PA1  |  PA22 |**PA2**|  PA23 |**PA3**|
// |  001  |  PB21 |  PA12 |  PB15 |  PA13 |  PA2  |  PA14 |  PA3  |
// |  010  |  PA0  |  PC3  |  PA1  |  PA22 |  PB3  |  PA23 |  PB4  |
// |  011  |  PB21 |  PA12 |  PB15 |  PA13 |  PB3  |  PA14 |  PB4  |
// |  100  |  PB16 |  PC1  |  PB17 |  PC2  |  PB18 |  PC3  |  PB19 |
// |  101  |  PC19 |  PC18 |  PA12 |  PB12 |  PA13 |  PB3  |  PC0  |
// |  110  |  PC19 |  PB11 |  PC14 |  PB12 |  PC15 |  PB3  |  PC0  |
//
// NOTE: The reference manual doesn't list open drain modes for GPIO modes
// But https://github.com/ch32-riscv-ug/CH32X035#errata claims it for for AF?
// Let's try and see...
const AF_OPEN_DRAIN_OUT: Cnf = Cnf::from_bits(0b11);

struct TimerDriver {
    led: matrix::Pins<'static>,
    tim1: Timer<'static, peripherals::TIM1>,
    tim2: Timer<'static, peripherals::TIM2>,

    row: usize,
    next_group: AltGroup,
}

impl TimerDriver {
    fn get_pwm(&self, col: usize) -> u16 {
        Matrix::fb().get_pwm(col, self.row, CYCLES)
    }

    fn setup_next_group(&mut self) {
        match self.next_group {
            AltGroup::Pos => {
                self.row = if self.row < matrix::ROWS - 1 {
                    self.row + 1
                } else {
                    0
                };
                self.next_group = AltGroup::Neg;

                // TIM2: Disable outputs during positive phase
                self.tim2.regs_advanced().ccer().write(|_| ());

                // TIM1: Enable positive outputs
                self.tim1.regs_advanced().ccer().write(|w| {
                    w.set_cce(0, true);
                    w.set_ccp(0, true);
                    w.set_cce(1, true);
                    w.set_ccp(1, true);
                    w.set_cce(2, true);
                    w.set_ccp(2, true);
                    w.set_cce(3, true);
                    w.set_ccp(3, true);
                });

                // Set PWM values for TIM1 positive channels
                self.tim1
                    .set_compare_value(Channel::Ch1, self.get_pwm(3) as u32);
                self.tim1
                    .set_compare_value(Channel::Ch2, self.get_pwm(2) as u32);
                self.tim1
                    .set_compare_value(Channel::Ch3, self.get_pwm(1) as u32);
                self.tim1
                    .set_compare_value(Channel::Ch4, self.get_pwm(0) as u32);

                // TIM1: Attach positive LED pins
                pac::GPIOB.cfghr().modify(|w| {
                    w.set_mode(1, Mode::OUTPUT_50MHZ);
                    w.set_cnf(1, AF_OPEN_DRAIN_OUT);
                    w.set_mode(2, Mode::OUTPUT_50MHZ);
                    w.set_cnf(2, AF_OPEN_DRAIN_OUT);
                    w.set_mode(3, Mode::OUTPUT_50MHZ);
                    w.set_cnf(3, AF_OPEN_DRAIN_OUT);
                    w.set_mode(4, Mode::OUTPUT_50MHZ);
                    w.set_cnf(4, AF_OPEN_DRAIN_OUT);
                });
            }

            AltGroup::Neg => {
                self.next_group = AltGroup::Pos;

                // TIM1: Enable complementary outputs
                self.tim1.regs_advanced().ccer().write(|w| {
                    w.set_ccne(0, true);
                    w.set_ccnp(0, true);
                    w.set_ccne(1, true);
                    w.set_ccnp(1, true);
                    w.set_ccne(2, true);
                    w.set_ccnp(2, true);
                });

                // TIM2: Enable outputs
                self.tim2.regs_advanced().ccer().write(|w| {
                    w.set_cce(0, true);
                    w.set_ccp(0, true);
                    w.set_cce(2, true);
                    w.set_ccp(2, true);
                    w.set_cce(3, true);
                    w.set_ccp(3, true);
                });

                // Set pwm values
                self.tim1
                    .set_compare_value(Channel::Ch1, self.get_pwm(6) as u32);
                self.tim1
                    .set_compare_value(Channel::Ch2, self.get_pwm(5) as u32);
                self.tim1
                    .set_compare_value(Channel::Ch3, self.get_pwm(4) as u32);
                self.tim2
                    .set_compare_value(Channel::Ch1, self.get_pwm(9) as u32);
                self.tim2
                    .set_compare_value(Channel::Ch3, self.get_pwm(8) as u32);
                self.tim2
                    .set_compare_value(Channel::Ch4, self.get_pwm(7) as u32);

                // TIM2: Attach led pins
                critical_section::with(|_| {
                    pac::GPIOA.cfglr().modify(|w| {
                        w.set_mode(0, Mode::OUTPUT_50MHZ);
                        w.set_cnf(0, AF_OPEN_DRAIN_OUT);
                        w.set_mode(2, Mode::OUTPUT_50MHZ);
                        w.set_cnf(2, AF_OPEN_DRAIN_OUT);
                        w.set_mode(3, Mode::OUTPUT_50MHZ);
                        w.set_cnf(3, AF_OPEN_DRAIN_OUT);
                    });
                });

                // TIM1: Attach negative led pins
                critical_section::with(|_| {
                    pac::GPIOB.cfglr().modify(|w| {
                        w.set_mode(6, Mode::OUTPUT_50MHZ);
                        w.set_cnf(6, AF_OPEN_DRAIN_OUT);
                        w.set_mode(7, Mode::OUTPUT_50MHZ);
                        w.set_cnf(7, AF_OPEN_DRAIN_OUT);
                    });
                });
                pac::GPIOB.cfghr().modify(|w| {
                    w.set_mode(0, Mode::OUTPUT_50MHZ);
                    w.set_cnf(0, AF_OPEN_DRAIN_OUT);
                });
            }
        }
    }

    fn advance(&mut self) {
        self.led.set_float_all();
        self.setup_next_group();
        self.led.set_high(self.row);
    }
}

#[interrupt]
fn TIM1_UP() {
    #[allow(static_mut_refs)]
    let matrix_driver = unsafe { TIMER_DRIVER.assume_init_mut() };

    if matrix_driver.tim1.clear_update_interrupt() {
        matrix_driver.advance();

        time::time_driver().advance();
    }
}

pub fn init(
    led: matrix::Pins<'static>,

    tim1: Peri<'static, peripherals::TIM1>,
    tim2: Peri<'static, peripherals::TIM2>,
) {
    let tim1 = Timer::new(tim1);
    let tim2 = Timer::new(tim2);

    // remaps: TIM1 remap 2 (0b010), TIM2 remap 0 (0b000)
    pac::AFIO.pcfr1().modify(|w| {
        w.set_tim1_rm(2);
        w.set_tim2_rm(0);
    });

    tim1.regs_basic().atrlr().write_value(CYCLES - 1);
    tim2.regs_basic().atrlr().write_value(CYCLES - 1);

    tim1.regs_advanced().chctlr_output(0).write(|w| {
        w.set_ocm(0, Ocm::PWMMODE2);
        w.set_ocm(1, Ocm::PWMMODE2);
    });
    tim1.regs_advanced().chctlr_output(1).write(|w| {
        w.set_ocm(0, Ocm::PWMMODE2);
        w.set_ocm(1, Ocm::PWMMODE2);
    });
    tim1.regs_advanced().bdtr().write(|w| w.set_moe(true));

    tim2.regs_advanced().chctlr_output(0).write(|w| {
        w.set_ocm(0, Ocm::PWMMODE2);
    });
    tim2.regs_advanced().chctlr_output(1).write(|w| {
        w.set_ocm(0, Ocm::PWMMODE2);
        w.set_ocm(1, Ocm::PWMMODE2);
    });
    tim2.regs_advanced().bdtr().write(|w| w.set_moe(true));

    // Enable interrupt
    tim1.regs_basic().dmaintenr().write(|r| r.set_uie(true));

    // Configure tim2 as slave of tim1 (tim1 enable also controls tim2)
    tim1.regs_advanced().ctlr2().write(|w| w.set_mms(0b001)); // Enable MMS
    tim2.regs_advanced().smcfgr().write(|w| w.set_sms(0b101));

    tim2.regs_advanced().ctlr1().write(|w| {
        w.set_arpe(true);
        w.set_dir(Dir::UP);
        w.set_cms(Cms::EDGEALIGNED);

        w.set_cen(true);
    });

    tim1.regs_advanced().ctlr1().write(|w| {
        w.set_arpe(true);
        w.set_dir(Dir::UP);
        w.set_cms(Cms::EDGEALIGNED);

        w.set_urs(Urs::COUNTERONLY); // Trigger interrupt only on overflow

        w.set_cen(true);
    });

    unsafe {
        #[allow(static_mut_refs)]
        TIMER_DRIVER.write(TimerDriver {
            led,
            tim1,
            tim2,

            row: matrix::ROWS - 1,
            next_group: AltGroup::Pos,
        });

        hal::interrupt::TIM1_UP.enable();
    }
}
