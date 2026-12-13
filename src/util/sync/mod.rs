use core::{
    cell::{Cell, RefCell},
    future::{poll_fn, Future},
    sync::atomic::{AtomicBool, Ordering},
    task::Poll,
};

use critical_section::Mutex;

pub struct Event(AtomicBool);

impl Event {
    pub const fn new() -> Self {
        Self(AtomicBool::new(false))
    }

    pub fn trigger(&self) {
        self.0.store(true, Ordering::Relaxed);
    }

    pub fn is_triggered(&self) -> bool {
        self.0.load(Ordering::Relaxed)
    }

    pub fn wait(&self) -> impl Future<Output = ()> + Send + Sync {
        poll_fn(|_| {
            if self.is_triggered() {
                self.0.store(false, Ordering::Relaxed);

                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
    }
}

pub struct Signal<T>(Mutex<Cell<Poll<T>>>);

impl<T> Signal<T> {
    pub const fn new() -> Self {
        Self(Mutex::new(Cell::new(Poll::Pending)))
    }

    pub fn signal(&self, val: T) {
        critical_section::with(|cs| self.0.borrow(cs).set(Poll::Ready(val)));
    }

    pub fn reset(&self) {
        critical_section::with(|cs| self.0.borrow(cs).set(Poll::Pending));
    }

    pub fn wait(&self) -> impl Future<Output = T> + '_ {
        poll_fn(|_| critical_section::with(|cs| self.0.borrow(cs).replace(Poll::Pending)))
    }

    pub fn try_take(&self) -> Option<T> {
        critical_section::with(|cs| match self.0.borrow(cs).replace(Poll::Pending) {
            Poll::Pending => None,
            Poll::Ready(val) => Some(val),
        })
    }

    pub fn signaled(&self) -> bool {
        critical_section::with(|cs| {
            let poll = self.0.borrow(cs).replace(Poll::Pending);
            let res = poll.is_ready();
            self.0.borrow(cs).set(poll);
            res
        })
    }
}

/// Single-receiver watch over the latest value. `try_get` marks the current
/// value as seen; `changed` resolves on the next modification afterwards.
pub struct Watch<T>(Mutex<RefCell<WatchState<T>>>);

struct WatchState<T> {
    val: Option<T>,
    seq: u32,
    seen: u32,
}

impl<T: Clone> Watch<T> {
    pub const fn new_with(init: T) -> Self {
        Self(Mutex::new(RefCell::new(WatchState {
            val: Some(init),
            seq: 0,
            seen: 0,
        })))
    }

    pub fn try_get(&self) -> Option<T> {
        critical_section::with(|cs| {
            let mut st = self.0.borrow(cs).borrow_mut();
            st.seen = st.seq;
            st.val.clone()
        })
    }

    pub fn changed(&self) -> impl Future<Output = T> + '_ {
        poll_fn(|_| {
            critical_section::with(|cs| {
                let mut st = self.0.borrow(cs).borrow_mut();
                if st.seq != st.seen {
                    st.seen = st.seq;
                    Poll::Ready(st.val.clone().expect("watch value unset"))
                } else {
                    Poll::Pending
                }
            })
        })
    }

    pub fn send_if_modified(&self, f: impl FnOnce(&mut Option<T>) -> bool) {
        critical_section::with(|cs| {
            let mut st = self.0.borrow(cs).borrow_mut();
            if f(&mut st.val) {
                st.seq = st.seq.wrapping_add(1);
            }
        });
    }
}

pub fn poll_while(mut f: impl FnMut() -> bool) -> impl Future<Output = ()> {
    poll_fn(move |_| if f() { Poll::Pending } else { Poll::Ready(()) })
}
