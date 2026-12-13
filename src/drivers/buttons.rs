use core::{
    future::poll_fn,
    sync::atomic::{AtomicBool, AtomicU8, Ordering},
    task::Poll,
};

/// Consecutive TKEY samples beyond the threshold to confirm a state change
const FILT_LEN: u8 = 16;
/// TODO tune on HW
const PRESS_DIV: u16 = 4;
const RELEASE_DIV: u16 = 8;
const BASELINE_SHIFT: u32 = 8;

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
struct TouchState {
    /// Baseline, tracked while the key is released
    baseline: u16,
    fcount: u8,
}

static mut TOUCH_STATE: [TouchState; 4] = [TouchState {
    baseline: 0,
    fcount: 0,
}; 4];

/// Feed one conversion of the key into the debouncer
pub(super) fn process_touch(idx: usize, val: u16) {
    let state = unsafe { &mut (*(&raw mut TOUCH_STATE))[idx] };
    let pressed = BTN_STATE[idx].load(Ordering::Relaxed);

    if state.baseline == 0 {
        state.baseline = val;
    }

    let thr = (state.baseline / if pressed { RELEASE_DIV } else { PRESS_DIV })
        * (if pressed {
            RELEASE_DIV - 1
        } else {
            PRESS_DIV - 1
        });
    // Touched pads read lower
    let disagrees = if pressed { val > thr } else { val < thr };

    if disagrees {
        if state.fcount < FILT_LEN {
            state.fcount += 1;
        } else {
            let next = !pressed;
            BTN_STATE[idx].store(next, Ordering::Relaxed);
            BTN_EVENT_SIGNAL.store(
                (1 << 7) | (u8::from(next) << 2) | (idx as u8),
                Ordering::Relaxed,
            );
            state.fcount = 0;
        }
    } else {
        state.fcount = 0;
        if !pressed {
            let baseline = state.baseline as i32;
            state.baseline = (baseline + ((val as i32 - baseline) >> BASELINE_SHIFT)) as u16;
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
