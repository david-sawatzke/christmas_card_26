//! Minimum VBUS limit.

pub mod usbpd;

// The card itself is powered from VBUS.
// TODO we might be able to go down to ~4V? Let's test on HW
pub const MV_MIN: u16 = 5000;
