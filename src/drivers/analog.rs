//! ADC: current & voltage sense, TKEY touch keys, analog watchdog overcurrent.
//!
//! Pinout:
//! - PA4 (ch 4): OPA2_OUT, 16x PGA of the 30 mΩ shunt
//! - PC0 (ch 10): VBUS/16
//! - PA5/PA6/PB0/PB1 (ch 5/6/8/9): touch keys
//!

use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicBool, AtomicU16, Ordering};

use embassy_time::{Duration, Ticker};
use hal::adc::{AnyAdcChannel, SampleTime};
use hal::interrupt::InterruptExt;
use hal::pac::gpio::vals::{Cnf, Mode};
use hal::{Peri, pac, peripherals};

use crate::drivers::buttons;
use crate::hal;
use crate::hal::adc::{Adc, AdcChannel, Config};

/// PSU return current at which the watchdog trips.
/// TODO should this really be a constant?
pub const OVERCURRENT_MA: u16 = 2000;

// 12 bit, 16x gain, 0.030 Ω: I = val/4095*3.3V/(16*0.03 Ω) ≈ val*1.679 mA
const MA_PER_COUNT: u32 = 168;
const MA_PER_COUNT_DIV: u32 = 100;
// VBUS/16 divider: U = val/4095*3.3V*16 = val*12.9 mV
const MV_NUM: u32 = 3300 * 16;
const MV_DEN: u32 = 4095;

// Button::Select, R, L, Start
const TOUCH_CH: [u8; 4] = [8, 6, 5, 9];
const CURRENT_CH: u8 = 4;

// TKEY timings in ADC clock cycles
// TODO tune on HW
const TOUCH_CHARGE: SampleTime = SampleTime::CYCLES11;
const TOUCH_CHARGE_OFFSET: u8 = 0x10;
const TOUCH_DISCHARGE: u8 = 0x08;

static CURRENT_MA: AtomicU16 = AtomicU16::new(0);
static VBUS_MV: AtomicU16 = AtomicU16::new(0);
static OVERCURRENT: AtomicBool = AtomicBool::new(false);
/// Current reading at zero current, calibration for the offset
static CURRENT_OFFSET: AtomicU16 = AtomicU16::new(0);

struct Analog {
    adc: Adc<'static, peripherals::ADC1>,
    isense: AnyAdcChannel<peripherals::ADC1>,
    vbus: AnyAdcChannel<peripherals::ADC1>,
}

static mut ANALOG: MaybeUninit<Analog> = MaybeUninit::uninit();

#[qingke_rt::interrupt]
fn ADC1() {
    if pac::ADC1.statr().read().awd() {
        pac::ADC1.statr().modify(|w| w.set_awd(false));
        OVERCURRENT.store(true, Ordering::Relaxed);
    }
}

#[allow(static_mut_refs)]
fn analog() -> &'static mut Analog {
    unsafe { ANALOG.assume_init_mut() }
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
) {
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

    // TKEY is a part (?) of the ADC, it *might* work together with normal ADC use?
    // TODO check this
    pac::ADC1.ctlr1().modify(|w| w.set_tkenable(true));

    // Put them into analog mode
    let _ = (
        touch1.degrade_adc(),
        touch2.degrade_adc(),
        touch3.degrade_adc(),
        touch4.degrade_adc(),
    );

    #[allow(static_mut_refs)]
    unsafe {
        ANALOG.write(Analog {
            adc,
            isense: isense.degrade_adc(),
            vbus: vbus.degrade_adc(),
        })
    };

    // Wait for the opamp to settle
    let mut delay = hal::delay::Delay;
    delay.delay_ms(5);

    // Average a bit
    let mut sum = 0;
    for _ in 0..16 {
        sum += convert_isense() as u32;
    }
    let offset = (sum / 16) as u16;
    CURRENT_OFFSET.store(offset, Ordering::Relaxed);

    // Analog watchdog on current sense, trips when exceeded
    let limit =
        offset.saturating_add((OVERCURRENT_MA as u32 * MA_PER_COUNT_DIV / MA_PER_COUNT) as u16);
    pac::ADC1.wdltr().write(|w| w.set_lt(0));
    pac::ADC1.wdhtr().write(|w| w.set_ht(limit.min(0xFFF)));
    pac::ADC1.ctlr1().modify(|w| {
        w.set_awdch(CURRENT_CH);
        w.set_awdsgl(true);
        w.set_awden(true);
        w.set_awdie(true);
    });
    unsafe {
        hal::interrupt::ADC1.enable();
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

fn convert_isense() -> u16 {
    let a = analog();
    a.adc.convert(&mut a.isense, SampleTime::CYCLES11)
}

/// Sample the touch keys, isense and vbus. T
/// Does a round-robin approach for the buttons and only occasionally samples the vbus
pub async fn run() {
    let mut touch_idx = 0;
    let mut tick: u32 = 0;
    // let mut oc_logged = false;
    let mut ticker = Ticker::every(Duration::from_millis(1));
    loop {
        ticker.next().await;

        buttons::process_touch(touch_idx, convert_touch(touch_idx));
        touch_idx = (touch_idx + 1) % TOUCH_CH.len();

        let ma = convert_isense().saturating_sub(CURRENT_OFFSET.load(Ordering::Relaxed)) as u32
            * MA_PER_COUNT
            / MA_PER_COUNT_DIV;
        CURRENT_MA.store(ma as u16, Ordering::Relaxed);

        if tick % 100 == 0 {
            let a = analog();
            let raw = a.adc.convert(&mut a.vbus, SampleTime::CYCLES11);
            let mv = raw as u32 * MV_NUM / MV_DEN;
            VBUS_MV.store(mv as u16, Ordering::Relaxed);
        }

        // if !oc_logged && overcurrent() {
        //     oc_logged = true;
        //     log::warn!("Overcurrent: {} mA limit tripped", OVERCURRENT_MA);
        // }
        // if tick % 1024 == 0 {
        //     log::info!("I={} mA U={} mV", current_ma(), vbus_mv());
        // }
        tick = tick.wrapping_add(1);
    }
}

pub fn current_ma() -> u16 {
    CURRENT_MA.load(Ordering::Relaxed)
}

pub fn vbus_mv() -> u16 {
    VBUS_MV.load(Ordering::Relaxed)
}

/// TODO think about whether this even makes sense in the first place
pub fn overcurrent() -> bool {
    OVERCURRENT.load(Ordering::Relaxed)
}

// TODO hook this up later
#[allow(dead_code)]
pub fn clear_overcurrent() {
    OVERCURRENT.store(false, Ordering::Relaxed);
}
