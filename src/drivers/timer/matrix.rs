use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

use ch32_hal::{
    Peri,
    gpio::AnyPin,
    pac::{
        self,
        gpio::vals::{Cnf, Mode},
    },
    peripherals,
};
use embassy_time::Duration;

// Gamma 2.2 LUT (8-bit output for 8-bit BAM): round(255 * (i / 255) ** 2.2).
#[rustfmt::skip]
const GAMMA_LUT: [u8; 256] = [
      0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
      0,   0,   0,   0,   0,   1,   1,   1,   1,   1,   1,   1,   2,   2,   2,   2,
      2,   2,   3,   3,   3,   3,   3,   4,   4,   4,   4,   5,   5,   5,   5,   6,
      6,   6,   7,   7,   7,   8,   8,   8,   9,   9,   9,  10,  10,  11,  11,  11,
     12,  12,  13,  13,  14,  14,  14,  15,  15,  16,  16,  17,  17,  18,  18,  19,
     20,  20,  21,  21,  22,  22,  23,  24,  24,  25,  25,  26,  27,  27,  28,  29,
     29,  30,  31,  31,  32,  33,  34,  34,  35,  36,  37,  37,  38,  39,  40,  41,
     41,  42,  43,  44,  45,  46,  47,  47,  48,  49,  50,  51,  52,  53,  54,  55,
     56,  57,  58,  59,  60,  61,  62,  63,  64,  65,  66,  67,  68,  69,  70,  71,
     72,  73,  75,  76,  77,  78,  79,  80,  82,  83,  84,  85,  86,  88,  89,  90,
     91,  93,  94,  95,  96,  98,  99, 100, 102, 103, 104, 106, 107, 109, 110, 111,
    113, 114, 116, 117, 118, 120, 121, 123, 124, 126, 127, 129, 130, 132, 133, 135,
    137, 138, 140, 141, 143, 145, 146, 148, 150, 151, 153, 154, 156, 158, 160, 161,
    163, 165, 166, 168, 170, 172, 174, 175, 177, 179, 181, 183, 184, 186, 188, 190,
    192, 194, 196, 198, 200, 202, 203, 205, 207, 209, 211, 213, 215, 217, 219, 221,
    224, 226, 228, 230, 232, 234, 236, 238, 240, 242, 245, 247, 249, 251, 253, 255,
];

// 510 us active + ~84 us row setup -> ~5.94 ms (~168 Hz) per 10-row frame.
pub const FRAME_DURATION: Duration = Duration::from_micros(6_000);

pub(super) const ROWS: usize = 10;
pub(super) const BIT_PLANES: usize = 8;
// GPIOA.CFGLR (0), GPIOB.CFGLR (1), GPIOB.CFGHR (2).
pub(super) const CFG_REGS: usize = 3;

static FB: Framebuffer = Framebuffer::new();

// The full electrical charlieplexing matrix.
// The last row isn't part of the "visible" matrix, but has the eyes.
#[derive(Debug)]
pub struct Framebuffer([[AtomicU8; ROWS - 1]; ROWS]);

impl Framebuffer {
    /// Dimensions of the visible matrix.
    /// The last ROW is used for the eyes instead.
    pub const WIDTH: usize = ROWS - 1;
    pub const HEIGHT: usize = ROWS - 1;

    pub const fn new() -> Self {
        Self([const { [const { AtomicU8::new(0) }; ROWS - 1] }; ROWS])
    }

    // The main matrix to draw on
    pub fn canvas(&self) -> &[[AtomicU8; Self::WIDTH]; Self::HEIGHT] {
        self.0[..Self::HEIGHT].try_into().unwrap()
    }

    pub fn try_load(&self, x: usize, y: usize) -> Option<u8> {
        Some(self.0.get(y)?.get(x)?.load(Ordering::Relaxed))
    }

    pub fn store(&self, x: usize, y: usize, val: u8) {
        self.canvas()[y][x].store(val, Ordering::Relaxed)
    }

    pub fn set_all(&self, val: u8) {
        for row in self.canvas() {
            for pixel in row {
                pixel.store(val, Ordering::Relaxed);
            }
        }
    }

    pub fn clear_all(&self) {
        self.set_all(0);
    }

    /// Gamma-corrected 8-bit brightness for electrical pixel
    fn gamma(&self, col: usize, row: usize) -> u8 {
        let x = if col <= row { col } else { col - 1 };
        GAMMA_LUT[self.try_load(x, row).unwrap_or(0) as usize]
    }
}

pub struct Pins<'a>(#[allow(dead_code)] [Peri<'a, AnyPin>; ROWS]);

impl<'a> Pins<'a> {
    pub fn new(
        led0: Peri<'a, peripherals::PB12>,
        led1: Peri<'a, peripherals::PB11>,
        led2: Peri<'a, peripherals::PB10>,
        led3: Peri<'a, peripherals::PB9>,
        led4: Peri<'a, peripherals::PB8>,
        led5: Peri<'a, peripherals::PB7>,
        led6: Peri<'a, peripherals::PB6>,
        led7: Peri<'a, peripherals::PA3>,
        led8: Peri<'a, peripherals::PA2>,
        led9: Peri<'a, peripherals::PA0>,
    ) -> Self {
        Self([
            led0.into(),
            led1.into(),
            led2.into(),
            led3.into(),
            led4.into(),
            led5.into(),
            led6.into(),
            led7.into(),
            led8.into(),
            led9.into(),
        ])
    }
}

#[derive(Clone, Copy)]
struct LedPin {
    port: u8,
    pin: u8,
    slot: u8,
}

impl LedPin {
    const fn new(port: u8, pin: u8) -> Self {
        Self {
            port,
            pin,
            slot: Self::cfg_slot(port, pin).unwrap() as u8,
        }
    }

    const fn cfg_slot(port: u8, pin: u8) -> Option<usize> {
        match (port, pin / 8) {
            (0, 0) => Some(0), // GPIOA.CFGLR
            (1, 0) => Some(1), // GPIOB.CFGLR
            (1, 1) => Some(2), // GPIOB.CFGHR
            _ => None,
        }
    }

    const fn shift(self) -> u32 {
        ((self.pin % 8) * 4) as u32
    }
}

// Non-LED configuration "base" of CFGxR, which the DMA data is based on.
// Allows changing the configuration without immediately overwriting it via the DMA
// The LED pins are zero in here (and should stay that way)
static BASE_CFG: [AtomicU32; CFG_REGS] = [const { AtomicU32::new(0) }; CFG_REGS];

pub struct Matrix;

impl Matrix {
    const LED_PINS: [LedPin; ROWS] = [
        LedPin::new(1, 12), // PB12
        LedPin::new(1, 11), // PB11
        LedPin::new(1, 10), // PB10
        LedPin::new(1, 9),  // PB9
        LedPin::new(1, 8),  // PB8
        LedPin::new(1, 7),  // PB7
        LedPin::new(1, 6),  // PB6
        LedPin::new(0, 3),  // PA3
        LedPin::new(0, 2),  // PA2
        LedPin::new(0, 0),  // PA0
    ];

    const CFG_FLOAT: u32 = Self::pin_cfg(Mode::INPUT, Cnf::FLOATING_IN__OPEN_DRAIN_OUT);
    const CFG_PP_OUT: u32 = Self::pin_cfg(Mode::OUTPUT_50MHZ, Cnf::ANALOG_IN__PUSH_PULL_OUT);

    const LED_MASK: [u32; CFG_REGS] = {
        let mut m = [0u32; CFG_REGS];
        let mut i = 0;
        while i < ROWS {
            let p = Self::LED_PINS[i];
            m[p.slot as usize] |= 0xf << p.shift();
            i += 1;
        }
        m
    };

    const PORT_LED_BITS: [u32; 2] = {
        let mut m = [0u32; 2];
        let mut i = 0;
        while i < ROWS {
            let p = Self::LED_PINS[i];
            m[p.port as usize] |= 1 << p.pin;
            i += 1;
        }
        m
    };

    const fn pin_cfg(mode: Mode, cnf: Cnf) -> u32 {
        ((cnf.to_bits() as u32) << 2) | (mode.to_bits() as u32)
    }

    const fn all_float(slot: usize) -> u32 {
        Self::LED_MASK[slot] & (0x1111_1111 * Self::CFG_FLOAT)
    }

    fn read_cfg(slot: usize) -> u32 {
        match slot {
            0 => pac::GPIOA.cfglr().read().0,
            1 => pac::GPIOB.cfglr().read().0,
            _ => pac::GPIOB.cfghr().read().0,
        }
    }

    fn write_cfg(slot: usize, val: u32) {
        match slot {
            0 => pac::GPIOA.cfglr().write_value(pac::gpio::regs::Cfglr(val)),
            1 => pac::GPIOB.cfglr().write_value(pac::gpio::regs::Cfglr(val)),
            _ => pac::GPIOB.cfghr().write_value(pac::gpio::regs::Cfghr(val)),
        }
    }

    pub fn fb() -> &'static Framebuffer {
        &FB
    }

    pub fn eye_left() -> &'static AtomicU8 {
        &FB.0[ROWS - 1][0]
    }

    pub fn eye_right() -> &'static AtomicU8 {
        &FB.0[ROWS - 1][Framebuffer::WIDTH - 1]
    }

    /// Snapshot non-LED pin configs once on startup. Everything after that has
    /// to go through our BASE_CFG registers
    pub(super) fn snapshot_base_gpio() {
        for slot in 0..CFG_REGS {
            BASE_CFG[slot].store(
                Self::read_cfg(slot) & !Self::LED_MASK[slot],
                Ordering::Relaxed,
            );
        }
    }

    pub(super) fn float_all_leds() {
        for slot in 0..CFG_REGS {
            Self::write_cfg(
                slot,
                BASE_CFG[slot].load(Ordering::Relaxed) | Self::all_float(slot),
            );
        }
    }

    pub(super) fn set_row_bshr(row: usize) {
        let active = Self::LED_PINS[row];
        for port in 0..2 {
            let bs = if port == active.port as usize {
                1 << active.pin
            } else {
                0
            };
            let br = Self::PORT_LED_BITS[port] & !bs;
            pac::GPIO(port)
                .bshr()
                .write_value(pac::gpio::regs::Bshr(bs | (br << 16)));
        }
    }

    pub(super) fn build_row_dma(row: usize, bufs: &mut [[u32; BIT_PLANES]; CFG_REGS]) {
        for slot in 0..CFG_REGS {
            bufs[slot].fill(BASE_CFG[slot].load(Ordering::Relaxed) | Self::all_float(slot));
        }

        let enable_pin = |bufs: &mut [[u32; BIT_PLANES]; CFG_REGS], idx: usize, mask: u8| {
            let p = Self::LED_PINS[idx];
            for bit in 0..BIT_PLANES {
                if mask & (1 << bit) != 0 {
                    bufs[p.slot as usize][bit] = (bufs[p.slot as usize][bit] & !(0xf << p.shift()))
                        | (Self::CFG_PP_OUT << p.shift());
                }
            }
        };

        enable_pin(bufs, row, 0xff);
        for col in 0..ROWS {
            if col != row {
                let g = FB.gamma(col, row);
                if g != 0 {
                    enable_pin(bufs, col, g);
                }
            }
        }
    }

    /// For cfg updates for pins that are part of the CFG register written by
    /// the DMA (and would thus be otherwise overwitten)
    pub fn set_non_led_pin(port: usize, pin: usize, mode: Mode, cnf: Cnf) {
        let shift = (pin % 8) * 4;
        let mask = !(0xfu32 << shift);
        let val = Self::pin_cfg(mode, cnf) << shift;

        if let Some(slot) = LedPin::cfg_slot(port as u8, pin as u8) {
            let cur = (BASE_CFG[slot].load(Ordering::Relaxed) & mask) | val;
            BASE_CFG[slot].store(cur & !Self::LED_MASK[slot], Ordering::Relaxed);
        } else if pin < 8 {
            pac::GPIO(port).cfglr().modify(|w| {
                w.set_mode(pin, mode);
                w.set_cnf(pin, cnf);
            });
        } else {
            pac::GPIO(port).cfghr().modify(|w| {
                w.set_mode(pin - 8, mode);
                w.set_cnf(pin - 8, cnf);
            });
        }
    }
}
