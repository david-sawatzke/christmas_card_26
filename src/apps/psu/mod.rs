//! PSU mode: a small lab supply on the USB-C port.

use core::sync::atomic::Ordering;

use embassy_futures::select::{Either3, select, select3};
use embassy_time::{Duration, Timer};

use crate::{
    apps::eyes,
    drivers::{
        analog::READINGS,
        buttons::{Button, Buttons, Event},
        matrix::{Framebuffer, Matrix},
        nfc,
        power::{
            self, POWER,
            usbpd::{self, Pdo, USBPD},
        },
    },
    util::ws2812::FilteredWs2812,
};

const STEP: u16 = 100;

const BRIGHT: u8 = 200;
const MID: u8 = 60;
const DIM: u8 = 24;
const HINT: u8 = 16;

// Shorter than the touch filter's ~64 ms edge, so presses cannot fall between awaits.
const REFRESH: Duration = Duration::from_millis(50);

#[derive(Clone, Copy, PartialEq)]
enum Page {
    SetV,
    SetI,
    Read,
}

impl Page {
    fn next(self) -> Self {
        match self {
            Self::SetV => Self::SetI,
            Self::SetI => Self::Read,
            Self::Read => Self::SetV,
        }
    }
}

fn step(val: u16, up: bool) -> u16 {
    if up {
        val.saturating_add(STEP)
    } else {
        val.saturating_sub(STEP)
    }
}

struct Psu {
    page: Page,
    mv: u16,
    ma: u16,
    blink_v: bool,
    blink_a: bool,
}

impl Psu {
    fn new() -> Self {
        Self {
            page: Page::SetV,
            mv: power::MV_MIN,
            ma: usbpd::DEFAULT_MA,
            blink_v: false,
            blink_a: false,
        }
    }

    fn active_pdo(&self, caps: &[Pdo], mv: u16) -> Option<Pdo> {
        let sticky = if POWER.is_enabled() && mv == self.mv {
            USBPD.active_pos()
        } else {
            None
        };
        usbpd::select_pdo(caps, mv, sticky)
    }

    // Zero means no source covers `mv`.
    fn limit(&self, caps: &[Pdo], mv: u16) -> u16 {
        if caps.is_empty() {
            usbpd::DEFAULT_MA
        } else {
            self.active_pdo(caps, mv).map_or(0, |p| p.ma)
        }
    }

    fn sync_capabilities(&mut self, caps: &[Pdo]) {
        let mut lim = self.limit(caps, self.mv);
        let mut changed = false;

        if !caps.is_empty() && lim == 0 {
            let safe_lim = self.limit(caps, power::MV_MIN);
            if safe_lim != 0 {
                self.mv = power::MV_MIN;
                lim = safe_lim;
                changed = true;
            }
        }

        if lim != 0 && self.ma > lim {
            self.ma = lim;
        }

        if changed {
            USBPD.request(self.mv, self.ma);
        }
    }

    // Increases/decreases the value
    fn notch(&mut self, caps: &[Pdo], up: bool) -> bool {
        if self.page == Page::Read && !POWER.is_enabled() {
            return false;
        }

        if self.page == Page::SetI {
            let Some(held) = self.active_pdo(caps, self.mv).filter(|p| p.pps) else {
                self.blink_a = true;
                return false;
            };

            let next = step(self.ma, up).clamp(held.ma.min(STEP), held.ma);
            if next == self.ma {
                return false;
            }
            self.ma = next;
            return true;
        }

        let next = step(self.mv, up);

        if POWER.is_enabled() {
            let Some(held) = self.active_pdo(caps, self.mv).filter(|p| p.pps) else {
                self.blink_v = true;
                return false;
            };

            if next < held.lo.max(power::MV_MIN) || next > held.hi {
                self.blink_v = true;
                return false;
            }

            self.mv = next;
            self.ma = self.ma.min(held.ma);
            return true;
        }

        let target = if usbpd::select_pdo(caps, next, None).is_some_and(|p| p.pps) {
            next
        } else {
            let mut edge = None;
            for &p in caps {
                if up && p.lo > self.mv && edge.is_none_or(|e| p.lo < e) {
                    edge = Some(p.lo);
                } else if !up && p.hi < self.mv && edge.is_none_or(|e| p.hi > e) {
                    edge = Some(p.hi);
                }
            }
            edge.unwrap_or(self.mv)
        };

        if target < power::MV_MIN || target == self.mv {
            return false;
        }

        self.mv = target;
        self.ma = self.ma.min(self.limit(caps, target));
        true
    }

    // Apply the voltage written over NFC, when it's safe to do so
    fn apply_nfc(&mut self, caps: &[Pdo], mv: u16) {
        if POWER.is_enabled() || mv < power::MV_MIN {
            return;
        }

        let lim = self.limit(caps, mv);
        if lim == 0 {
            return;
        }

        self.page = Page::SetV;
        self.mv = mv;
        self.ma = self.ma.min(lim);
        self.blink_v = false;
        self.blink_a = false;
        USBPD.request(self.mv, self.ma);
        self.draw(caps, false, false);
    }

    fn draw(&self, caps: &[Pdo], hide_v: bool, hide_a: bool) {
        let on = POWER.is_enabled();
        let current = READINGS.current_ma();
        // This measurement is upstream of the power switch
        let vbus_mv = if on { READINGS.vbus_mv() } else { 0 };

        // dV and cA, three digits each (we can't fit more)
        let (volts, amps) = match self.page {
            Page::SetV | Page::SetI if caps.is_empty() => (self.mv / 100, None),
            Page::SetV | Page::SetI => {
                let ma = match self.active_pdo(caps, self.mv) {
                    Some(p) if p.pps => self.ma.min(p.ma),
                    Some(p) => p.ma,
                    None => 0,
                };
                (self.mv / 100, Some(ma / 10))
            }
            Page::Read => ((vbus_mv + 50) / 100, Some((current + 5) / 10)),
        };
        let (volts_bright, amps_bright) = match self.page {
            Page::SetV => (BRIGHT, MID),
            Page::SetI => (MID, BRIGHT),
            Page::Read => (BRIGHT, BRIGHT),
        };

        Matrix::fb().clear_all();

        if !hide_v {
            blit(0, Some(volts), volts_bright);
        }

        if !hide_a {
            blit(Framebuffer::HEIGHT - GLYPH_HEIGHT, amps, amps_bright);
        }

        // Let the eye brightness scale with the current
        let mut glow = 0;
        for &(ma, g) in &GLOW {
            if current >= ma {
                glow = g;
            }
        }

        set_eyes(if on { glow } else { 0 });
    }
}

pub async fn run(filt_ws2812: &mut FilteredWs2812<'_>) {
    let mut state = Psu::new();

    eyes::set_owned(true);
    // Blank the strip while PSU mode runs to avoid LDO overheating.
    filt_ws2812.clear().await;
    POWER.disable();
    let _ = POWER.take_tripped();
    nfc::clear_written();

    let caps = USBPD.caps();
    state.sync_capabilities(&caps);
    USBPD.request(state.mv, state.ma);

    show_splash().await;

    loop {
        let action = select3(
            next_press(),
            nfc::wait_for_written_text(parse_voltage_mv),
            idle(&mut state),
        )
        .await;

        let caps = USBPD.caps();
        state.sync_capabilities(&caps);

        let button = match action {
            Either3::First(button) => button,
            Either3::Second(Some(mv)) => {
                state.apply_nfc(&caps, mv);
                continue;
            }
            Either3::Second(None) => continue,
            Either3::Third(never) => never,
        };

        state.blink_v = false;
        state.blink_a = false;

        match button {
            Button::Start => {
                if POWER.is_enabled() {
                    POWER.disable();
                } else if USBPD.settled() && state.limit(&caps, state.mv) != 0 {
                    POWER.enable();
                } else {
                    state.blink_v = true;
                    state.blink_a = true;
                }
            }
            Button::Select => {
                // Hold dims until exit; release changes page.
                state.draw(&caps, false, false);
                if select(dim_to_exit(), wait_release(Button::Select))
                    .await
                    .is_first()
                {
                    break;
                }

                state.page = state.page.next();
            }
            button @ (Button::L | Button::R) => {
                let up = button == Button::R;
                let mut delay = Duration::from_millis(400);

                loop {
                    let caps = USBPD.caps();
                    state.sync_capabilities(&caps);

                    if !state.notch(&caps, up) {
                        break;
                    }

                    USBPD.request(state.mv, state.ma);
                    state.draw(&caps, false, false);

                    if select(Timer::after(delay), wait_release(button))
                        .await
                        .is_second()
                    {
                        break;
                    }

                    delay = Duration::from_millis(150);
                }
            }
        }
    }

    // Drop output and return VBUS to 5 V before unblanking full-brightness LEDs.
    POWER.disable();
    USBPD.request_safe_5v();
    let _ = select(
        async {
            while !USBPD.settled() {
                Timer::after(REFRESH).await;
            }
        },
        Timer::after_millis(500),
    )
    .await;

    set_eyes(255);
    eyes::set_owned(false);
}

async fn show_splash() {
    for art in &SPLASH {
        let fb = Matrix::fb();
        fb.clear_all();

        for (y, row) in art.iter().enumerate() {
            for x in 0..9 {
                if row & (1 << (8 - x)) != 0 {
                    fb.store(x, y, BRIGHT);
                }
            }
        }
        set_eyes(0);

        if select(Timer::after_secs(2), next_press()).await.is_second() {
            break;
        }
    }
}

async fn dim_to_exit() {
    const EXIT_STEPS: u8 = 12; // 600 ms at REFRESH
    const DIM_STEP: u8 = 255 / EXIT_STEPS + 1; // reach black on the last step

    for _ in 0..EXIT_STEPS {
        Timer::after(REFRESH).await;

        for row in Matrix::fb().canvas() {
            for pixel in row {
                let value = pixel.load(Ordering::Relaxed);
                pixel.store(value.saturating_sub(DIM_STEP), Ordering::Relaxed);
            }
        }

        for eye in [Matrix::eye_left(), Matrix::eye_right()] {
            let value = eye.load(Ordering::Relaxed);
            eye.store(value.saturating_sub(DIM_STEP), Ordering::Relaxed);
        }
    }
}

// Releases must not interrupt a refusal blink.
async fn next_press() -> Button {
    loop {
        if let Event {
            pressed: true,
            button,
        } = Buttons::event().await
        {
            return button;
        }
    }
}

async fn idle(state: &mut Psu) -> ! {
    if state.blink_v || state.blink_a {
        let caps = USBPD.caps();
        for (hide_v, hide_a) in [
            (state.blink_v, state.blink_a),
            (false, false),
            (state.blink_v, state.blink_a),
            (false, false),
        ] {
            state.draw(&caps, hide_v, hide_a);
            Timer::after_millis(150).await;
        }

        state.blink_v = false;
        state.blink_a = false;
    }

    loop {
        if POWER.take_tripped() {
            set_eyes(255);
            Timer::after_millis(350).await;
        }

        let caps = USBPD.caps();
        state.sync_capabilities(&caps);
        state.draw(&caps, false, false);
        Timer::after(REFRESH).await;
    }
}

// Poll the level instead of consuming button events.
async fn wait_release(button: Button) {
    while Buttons::get(button) {
        Timer::after(REFRESH).await;
    }
}

fn parse_voltage_mv(text: &str) -> Option<u16> {
    let digits = text.trim_ascii();
    if digits.is_empty() {
        return None;
    }
    let mut val = 0u16;
    for &b in digits.as_bytes() {
        if !b.is_ascii_digit() {
            return None;
        }
        val = val.checked_mul(10)?.checked_add((b - b'0') as u16)?;
    }
    (val >= power::MV_MIN).then_some(val)
}

fn blit(y0: usize, value: Option<u16>, bright: u8) {
    let (digits, lead) = match value {
        Some(v) => {
            let v = v.min(999);
            let d = [(v / 100) as u8, (v / 10 % 10) as u8, (v % 10) as u8];
            // Dim leading zeros, except for `000`.
            let lead = if d[0] != 0 {
                0
            } else if d[1] != 0 {
                1
            } else if d[2] != 0 {
                2
            } else {
                0
            };
            (d, lead)
        }
        None => ([DASH_GLYPH; 3], 0),
    };

    for (i, &glyph) in digits.iter().enumerate() {
        let on = if i < lead { DIM } else { bright };
        let hint = (on / 3).max(HINT);
        blit_glyph(i * GLYPH_WIDTH, y0, glyph, on, hint);
    }
}

fn blit_glyph(x: usize, y: usize, glyph: u8, on: u8, hint: u8) {
    let (on_mask, hint_mask) = GLYPHS[glyph as usize];
    let fb = Matrix::fb();
    let mut bit = 1u16 << (GLYPH_WIDTH * GLYPH_HEIGHT - 1);

    for row in 0..GLYPH_HEIGHT {
        for col in 0..GLYPH_WIDTH {
            let val = if on_mask & bit != 0 {
                on
            } else if hint_mask & bit != 0 {
                hint
            } else {
                0
            };
            bit >>= 1;

            if val != 0 {
                fb.store(x + col, y + row, val);
            }
        }
    }
}

fn set_eyes(value: u8) {
    Matrix::eye_left().store(value, Ordering::Relaxed);
    Matrix::eye_right().store(value, Ordering::Relaxed);
}

const GLYPH_WIDTH: usize = 3;
const GLYPH_HEIGHT: usize = 4;
const DASH_GLYPH: u8 = 10;

// 3x4 masks, left tuple is full brightness,
// right one is the hint at lower brightness
// TODO check on HW whether the hint helps
const GLYPHS: [(u16, u16); 11] = [
    (0b011_000_000_011, 0b000_011_011_000), // 0
    (0b001_001_001_001, 0b000_000_000_000), // 1
    (0b011_001_010_011, 0b000_000_000_000), // 2
    (0b011_001_001_011, 0b000_000_010_000), // 3
    (0b010_011_001_001, 0b000_000_000_000), // 4
    (0b011_010_001_011, 0b000_000_000_000), // 5
    (0b010_010_011_011, 0b001_000_000_000), // 6
    (0b011_001_001_001, 0b000_000_000_000), // 7
    (0b011_110_011_110, 0b000_001_100_000), // 8
    (0b011_011_001_001, 0b000_000_000_010), // 9
    (0b000_000_111_000, 0b000_000_000_000), // -
];

// Connector helper (+ & -)
// And the dV/cA scale helper
const SPLASH: [[u16; 9]; 2] = [
    [
        0b000_111_011,
        0b001_110_001,
        0b001_111_011,
        0b000_111_111,
        0b000_000_000,
        0b111_111_000,
        0b111_111_100,
        0b100_001_100,
        0b111_111_000,
    ],
    [
        0b001_010_010,
        0b011_010_010,
        0b101_010_010,
        0b011_001_100,
        0b000_000_000,
        0b000_001_100,
        0b011_010_010,
        0b100_011_110,
        0b011_010_010,
    ],
];

// threshold mA, eye brightness
// TODO check on HW
const GLOW: [(u16, u8); 10] = [
    (0, 100),
    (2, 117),
    (5, 134),
    (10, 151),
    (20, 168),
    (50, 186),
    (100, 203),
    (200, 220),
    (500, 237),
    (1000, 255),
];
