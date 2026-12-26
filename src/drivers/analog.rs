//! ADC: current & voltage sense and TKEY touch keys.
//!
//! Pinout:
//! - PA4 (ch 4): OPA2_OUT, 16x PGA of the 30 mΩ shunt
//! - PC0 (ch 10): VBUS/16
//! - PA5/PA6/PB0/PB1 (ch 5/6/8/9): touch keys
//!

use core::sync::atomic::{AtomicU16, Ordering};

use embassy_time::{Duration, Ticker};
use hal::adc::{AnyAdcChannel, SampleTime};
use hal::pac::gpio::vals::{Cnf, Mode};
use hal::{Peri, pac, peripherals};

use crate::drivers::buttons;
use crate::hal;
use crate::hal::adc::{Adc, AdcChannel, Config};

// 12 bit, 16x gain, 0.030 Ω: I = val/4095*3.3V/(16*0.03 Ω) ≈ val*1.679 mA
const MA_PER_COUNT: u32 = 168;
const MA_PER_COUNT_DIV: u32 = 100;
const OFFSET_SAMPLES: u32 = 64;
const ISENSE_PERIOD: Duration = Duration::from_micros(200);
// VBUS/16 divider: U = val/4095*3.3V*16 = val*12.9 mV
const MV_NUM: u32 = 3300 * 16;
const MV_DEN: u32 = 4095;

// Button::Select/Menu, R , L, Start/Enter
const TOUCH_CH: [u8; 4] = [8, 5, 9, 6];
const TOUCH_NOMINAL_BASE: [u16; 4] = [658, 630, 600, 630];

// TKEY timings in ADC clock cycles
// TODO tune on HW
const TOUCH_CHARGE: SampleTime = SampleTime::CYCLES11;
const TOUCH_CHARGE_OFFSET: u8 = 0x10;
const TOUCH_DISCHARGE: u8 = 0x08;

pub static READINGS: Readings = Readings::new();

pub struct Readings {
    current_ma: AtomicU16,
    vbus_mv: AtomicU16,
}

impl Readings {
    pub const fn new() -> Self {
        Self {
            current_ma: AtomicU16::new(0),
            vbus_mv: AtomicU16::new(0),
        }
    }

    pub fn current_ma(&self) -> u16 {
        self.current_ma.load(Ordering::Relaxed)
    }

    pub fn vbus_mv(&self) -> u16 {
        self.vbus_mv.load(Ordering::Relaxed)
    }
}

pub struct Analog {
    adc: Adc<'static, peripherals::ADC1>,
    isense: AnyAdcChannel<peripherals::ADC1>,
    vbus: AnyAdcChannel<peripherals::ADC1>,
    /// Current reading at zero current, calibration for the offset
    offset: u16,
    touch: [buttons::TouchState; TOUCH_CH.len()],
}

/// Configure OPA2 as 16x PGA for the shunt and init the ADC.
pub fn init(
    adc: Peri<'static, peripherals::ADC1>,
    isense: Peri<'static, peripherals::PA4>,
    vbus: Peri<'static, peripherals::PC0>,
    touch1: Peri<'static, peripherals::PA5>,
    touch2: Peri<'static, peripherals::PA6>,
    touch3: Peri<'static, peripherals::PB0>,
    touch4: Peri<'static, peripherals::PB1>,
) -> Analog {
    // Unlock CMP/OPA registers
    pac::OPA.opa_key().write(|w| w.set_opa_key(0x45670123));
    pac::OPA.opa_key().write(|w| w.set_opa_key(0xCDEF89AB));

    // The OPA2 input should be set to analog as well (according to the RM)
    pac::GPIOB.cfglr().modify(|w| {
        w.set_mode(3, Mode::INPUT);
        w.set_cnf(3, Cnf::ANALOG_IN__PUSH_PULL_OUT);
    });

    // OPA2: in on PB3, *16, out on PA4
    pac::OPA.ctlr1().write(|w| {
        w.set_en2(true);
        w.set_mode2(false); // PA4 out
        w.set_psel2(0b01); // PB3 in
        w.set_fb_en2(true); // Internal feedback
        w.set_nsel2(0b101); // with *16 amplification
        w.set_opa_lock(true);
    });

    // Get the ADC as slow as possible to get better readings
    let adc = Adc::new(
        adc,
        Config {
            clkdiv: 0b111,
            channel_count: 1,
        },
    );

    // Note: CYCLES11 is the max sample time, so high-impedance sources
    // could retain S&H charge from previous conversions
    pac::ADC1.ctlr1().modify(|w| w.set_tkenable(true));

    // Put them into analog mode
    let _ = (
        touch1.degrade_adc(),
        touch2.degrade_adc(),
        touch3.degrade_adc(),
        touch4.degrade_adc(),
    );

    let mut analog = Analog {
        adc,
        isense: isense.degrade_adc(),
        vbus: vbus.degrade_adc(),
        offset: 0,
        touch: TOUCH_NOMINAL_BASE.map(buttons::TouchState::new),
    };

    // Wait for the opamp to settle
    let mut delay = hal::delay::Delay;
    delay.delay_ms(5);

    // Average a bit
    let mut sum = 0;
    for _ in 0..OFFSET_SAMPLES {
        sum += analog.convert_isense() as u32;
    }
    analog.offset = (sum / OFFSET_SAMPLES) as u16;
    analog
}

struct IsenseFilter {
    avg: u32,
    offset: u16,
    fast_cnt: u8,
    fast: bool,
}

impl IsenseFilter {
    /// Steady-state IIR shif
    const SHIFT: u32 = 8;
    /// Step-response IIR shift
    const FAST_SHIFT: u32 = 3;

    fn new(offset: u16) -> Self {
        Self {
            avg: (offset as u32) << Self::SHIFT,
            offset,
            fast_cnt: 0,
            fast: false,
        }
    }

    fn update(&mut self, raw: u16) -> u16 {
        let cur = ((self.avg + (1 << (Self::SHIFT - 1))) >> Self::SHIFT) as u16;
        let err = raw.abs_diff(cur);
        // Enter fast mode after 4 samples beyond 12 (~20 mA);
        // exit once back within 4 (~7 mA).
        if err > 12 {
            if self.fast_cnt < 4 {
                self.fast_cnt += 1;
            } else {
                self.fast = true;
            }
        } else {
            self.fast_cnt = 0;
            if err < 4 {
                self.fast = false;
            }
        }

        if self.fast {
            let scaled = (raw as u32) << (Self::SHIFT - Self::FAST_SHIFT);
            self.avg = self.avg - (self.avg >> Self::FAST_SHIFT) + scaled;
        } else {
            self.avg = self.avg - (self.avg >> Self::SHIFT) + raw as u32;
        }

        let offset_fp = (self.offset as u32) << Self::SHIFT;
        (self.avg.saturating_sub(offset_fp) * MA_PER_COUNT / (MA_PER_COUNT_DIV << Self::SHIFT))
            as u16
    }
}

fn convert_touch(idx: usize) -> u16 {
    let adc = pac::ADC1;
    let ch = TOUCH_CH[idx];

    adc.samptr2()
        .modify(|w| w.set_smp(ch as usize, TOUCH_CHARGE));
    adc.rsqr3().modify(|w| w.set_sq(0, ch));
    adc.statr().modify(|w| w.set_eoc(false));
    adc.tkey_chgoffset().write_value(TOUCH_CHARGE_OFFSET);
    // Starts the conversion on this write
    adc.tkey_act_dcg().write_value(TOUCH_DISCHARGE);
    while !adc.statr().read().eoc() {}
    adc.rdatar().read().data()
}

impl Analog {
    fn convert_isense(&mut self) -> u16 {
        self.adc.convert(&mut self.isense, SampleTime::CYCLES11)
    }

    /// Sample the touch keys, isense and vbus.
    /// Does a round-robin approach for the buttons and only occasionally samples the vbus
    pub async fn run(&mut self) {
        let mut touch_idx = 0;
        let mut tick: u32 = 0;
        let mut isense = IsenseFilter::new(self.offset);
        let mut ticker = Ticker::every(ISENSE_PERIOD);
        loop {
            ticker.next().await;

            // running at ~1 MHz
            if tick % 5 == 0 {
                self.touch[touch_idx].process(touch_idx, convert_touch(touch_idx));
                touch_idx = (touch_idx + 1) % TOUCH_CH.len();
            }

            let ma = isense.update(self.convert_isense());
            READINGS.current_ma.store(ma, Ordering::Relaxed);

            // Keep VBUS at 10 Hz (500 * 200 us).
            if tick % 500 == 0 {
                let raw = self.adc.convert(&mut self.vbus, SampleTime::CYCLES11);
                let mv = raw as u32 * MV_NUM / MV_DEN;
                READINGS.vbus_mv.store(mv as u16, Ordering::Relaxed);
            }

            // if tick % 1024 == 0 {
            //     log::info!("I={} mA U={} mV", current_ma(), vbus_mv());
            // }
            tick = tick.wrapping_add(1);
        }
    }
}
