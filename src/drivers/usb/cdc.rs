//! CDC-ACM console plumbing.
//!
use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU16, Ordering};

use ch32_hal::interrupt::{InterruptExt, USBFS};

use super::usb::UsbIf;

struct Ring<const N: usize> {
    head: AtomicU16,
    tail: AtomicU16,
    buf: UnsafeCell<[u8; N]>,
}

unsafe impl<const N: usize> Sync for Ring<N> {}

impl<const N: usize> Ring<N> {
    const fn new() -> Self {
        assert!(N.is_power_of_two());
        Self {
            head: AtomicU16::new(0),
            tail: AtomicU16::new(0),
            buf: UnsafeCell::new([0; N]),
        }
    }

    fn push(&self, bytes: &[u8]) {
        let mask = (N - 1) as u16;
        let mut h = self.head.load(Ordering::Relaxed);
        let t = self.tail.load(Ordering::Relaxed);
        for &b in bytes {
            let next = (h + 1) & mask;
            if next == t {
                break; // full ⇒ drop the rest
            }
            unsafe { (*self.buf.get())[h as usize] = b };
            h = next;
        }
        self.head.store(h, Ordering::Release);
    }

    fn pop_into(&self, out: &mut [u8]) -> usize {
        let mask = (N - 1) as u16;
        let h = self.head.load(Ordering::Acquire);
        let mut t = self.tail.load(Ordering::Relaxed);
        let mut n = 0;
        while t != h && n < out.len() {
            out[n] = unsafe { (*self.buf.get())[t as usize] };
            t = (t + 1) & mask;
            n += 1;
        }
        self.tail.store(t, Ordering::Release);
        n
    }

    fn pop(&self) -> Option<u8> {
        let mut b = [0u8; 1];
        (self.pop_into(&mut b) == 1).then_some(b[0])
    }
}

/// Log output for our logger implementation
static TX: Ring<1024> = Ring::new();

/// Unused input
static RX: Ring<256> = Ring::new();

pub fn write(bytes: &[u8]) {
    critical_section::with(|_| TX.push(bytes));
    // Get the usb peripheral to push it out next
    USBFS.pend();
}

pub struct Writer;

impl core::fmt::Write for Writer {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        write(s.as_bytes());
        Ok(())
    }
}

#[allow(dead_code)]
pub fn read() -> Option<u8> {
    RX.pop()
}

/// Should be called from USB ISR only
pub(crate) fn push_rx(bytes: &[u8]) {
    RX.push(bytes);
}

// Callback
pub(crate) fn poll_tx(usbif: &mut UsbIf<5>) {
    if usbif.usb_in_armed(3) {
        return;
    }
    let mut chunk = [0u8; 64];
    let len = TX.pop_into(&mut chunk);
    if len > 0 {
        let tok = usbif.usb_in_toggle(3);
        usbif.usb_send_data(3, &chunk[..len], tok);
    }
}
