use core::{
    future::poll_fn,
    sync::atomic::{AtomicBool, AtomicU8, Ordering},
    task::Poll,
};

/// Consecutive hits to trigger a pressed event
const PRESS_HITS: u8 = 3;
/// Idle samples before releasing
const RELEASE_SAMPLES: u8 = 11;
/// Threshholds to hit/release. Menu/Enter are less sensitive as they're unde soldermask
const PRESS_DIV: [u16; 4] = [8, 6, 6, 8];
const RELEASE_DIV: [u16; 4] = [12, 10, 10, 12];
/// Only adapt baseline within ~3% of idle (or after half a second of quiet samples)
/// Otherwise we miscalibrate if a button is held while plugging in
const BASELINE_LOCK_DIV: u16 = 32;
const BASELINE_SHIFT: u32 = 8;
const QUIET_JITTER: u16 = 12;
const QUIET_SAMPLES: u8 = 128;

static BTN_STATE: [AtomicBool; 4] = [
    AtomicBool::new(false),
    AtomicBool::new(false),
    AtomicBool::new(false),
    AtomicBool::new(false),
];

static BTN_EVENT_SIGNAL: AtomicU8 = AtomicU8::new(0);

#[derive(Debug, Eq, PartialEq, Clone, Copy)]
#[repr(usize)]
pub enum Button {
    Start = 3,
    Select = 0,
    L = 2,
    R = 1,
}

impl TryFrom<usize> for Button {
    type Error = ();

    fn try_from(value: usize) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Select),
            1 => Ok(Self::R),
            2 => Ok(Self::L),
            3 => Ok(Self::Start),
            _ => Err(()),
        }
    }
}

#[derive(Debug, Eq, PartialEq, Clone, Copy)]
pub struct Event {
    pub button: Button,
    pub pressed: bool,
}

#[derive(Clone, Copy)]
pub(super) struct TouchState {
    /// Fixed-point baseline (shifted by BASELINE_SHIFT), based on idle
    baseline_fp: u32,
    prev_val: u16,
    quiet: u8,
    hits: u8,
    idle: u8,
}

impl TouchState {
    pub(super) const fn new(nominal_baseline: u16) -> Self {
        Self {
            baseline_fp: (nominal_baseline as u32) << BASELINE_SHIFT,
            prev_val: nominal_baseline,
            quiet: 0,
            hits: 0,
            idle: 0,
        }
    }

    fn baseline(&self) -> u16 {
        (self.baseline_fp >> BASELINE_SHIFT) as u16
    }

    fn set_pressed(idx: usize, pressed: bool) {
        BTN_STATE[idx].store(pressed, Ordering::Relaxed);
        BTN_EVENT_SIGNAL.store(
            (1 << 7) | (u8::from(pressed) << 2) | (idx as u8),
            Ordering::Relaxed,
        );
    }

    /// Feed one conversion of the key into the debouncer
    pub(super) fn process(&mut self, idx: usize, val: u16) {
        let pressed = BTN_STATE[idx].load(Ordering::Relaxed);

        if val.abs_diff(self.prev_val) <= QUIET_JITTER {
            self.quiet = self.quiet.saturating_add(1);
        } else {
            self.quiet = 0;
        }
        self.prev_val = val;

        let baseline = self.baseline();
        let diff = val.abs_diff(baseline);
        let div = if pressed {
            RELEASE_DIV[idx]
        } else {
            PRESS_DIV[idx]
        };
        let active = diff > baseline / div;

        if active {
            self.idle = 0;
            self.hits = (self.hits + 1).min(PRESS_HITS);
            if !pressed && self.hits == PRESS_HITS {
                Self::set_pressed(idx, true);
            }
        } else {
            if self.idle < RELEASE_SAMPLES {
                self.idle += 1;
            } else {
                self.hits = 0;
                if pressed {
                    Self::set_pressed(idx, false);
                }
            }
            // Adapt baseline inside usual idle band or if we think that it's
            // been quite ⇒ no touch events happened
            // To account for card-to-card variations
            // TODO check whether this is really necessary
            if !pressed
                && (diff <= baseline / BASELINE_LOCK_DIV
                    || (self.quiet >= QUIET_SAMPLES && (480..=850).contains(&val)))
            {
                self.baseline_fp =
                    self.baseline_fp - (self.baseline_fp >> BASELINE_SHIFT) + val as u32;
            }
        }
    }
}

pub struct Buttons;

impl Buttons {
    pub fn get(btn: Button) -> bool {
        BTN_STATE[btn as usize].load(Ordering::Relaxed)
    }

    pub fn event() -> impl Future<Output = Event> {
        poll_fn(|_| {
            let val = BTN_EVENT_SIGNAL.load(Ordering::Relaxed);
            if val != 0 {
                BTN_EVENT_SIGNAL.store(0, Ordering::Relaxed);

                Poll::Ready(Event {
                    button: Button::try_from(val as usize & ((1 << 2) - 1)).unwrap(),
                    pressed: val & (1 << 2) != 0,
                })
            } else {
                Poll::Pending
            }
        })
    }
}
