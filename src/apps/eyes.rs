use core::sync::atomic::Ordering;

use embassy_time::{Duration, Timer};

use crate::{drivers::matrix::Matrix, util::rand::WhiteNoiseGenerator};

// Let's the eyes blink at random intervals
pub async fn blink() {
    let mut noisegen = WhiteNoiseGenerator::new();

    loop {
        set_eyes(255);
        Timer::after(Duration::from_secs((2 + noisegen.rand8() % 6) as u64)).await;

        // Blink
        set_eyes(0);
        Timer::after(Duration::from_millis((80 + noisegen.rand8() % 70) as u64)).await;
    }
}

fn set_eyes(val: u8) {
    Matrix::eye_left().store(val, Ordering::Relaxed);
    Matrix::eye_right().store(val, Ordering::Relaxed);
}
