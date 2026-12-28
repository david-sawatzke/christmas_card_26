use core::{
    future::Future,
    pin::Pin,
    sync::atomic::Ordering,
    task::{Context, Poll},
};

use embassy_time::{Duration, Instant, Timer};

use crate::drivers::matrix::Framebuffer;

const INTERVAL: Duration = Duration::from_millis(60);
const MIN_BRIGHTNESS: u8 = 16;
const MAX_BRIGHTNESS: u8 = 42;

#[derive(Clone, Copy)]
enum Shape {
    Left {
        skip_rows: [usize; 2],
    },
    FourInARow {
        base_y: usize,
        width: usize,
        height: usize,
    },
}

pub struct Border {
    shape: Shape,
    next: Instant,
    timer: Timer,
    brightness: u8,
    inc: bool,
}

impl Border {
    pub fn left(skip_rows: [usize; 2]) -> Self {
        Self::new(Shape::Left { skip_rows })
    }

    pub fn four_in_a_row(base_y: usize, width: u8, height: u8) -> Self {
        Self::new(Shape::FourInARow {
            base_y,
            width: width as usize,
            height: height as usize,
        })
    }

    fn new(shape: Shape) -> Self {
        let next = Instant::now() + INTERVAL;
        Self {
            shape,
            next,
            timer: Timer::at(next),
            brightness: MIN_BRIGHTNESS,
            inc: false,
        }
    }

    pub fn next_instant(&self) -> Instant {
        self.next
    }

    pub fn draw(&self, fb: &Framebuffer) {
        match self.shape {
            Shape::Left { skip_rows } => {
                for (y, row) in fb.canvas().iter().enumerate() {
                    if y != skip_rows[0] && y != skip_rows[1] {
                        row[0].store(self.brightness, Ordering::Relaxed);
                    }
                }
            }
            Shape::FourInARow {
                base_y,
                width,
                height,
            } => {
                for row in fb.canvas() {
                    row[width].store(self.brightness, Ordering::Relaxed);
                    row[width + 1].store(self.brightness, Ordering::Relaxed);
                }

                for field in &fb.canvas()[base_y + height][..=width + 1] {
                    field.store(self.brightness, Ordering::Relaxed);
                }
            }
        }
    }

    fn advance(&mut self) {
        if self.brightness <= MIN_BRIGHTNESS {
            self.inc = true;
            self.brightness = MIN_BRIGHTNESS;
        } else if self.brightness >= MAX_BRIGHTNESS {
            self.inc = false;
        }

        if self.inc {
            self.brightness += 1;
        } else {
            self.brightness -= 1;
        }
    }
}

impl Future for Border {
    type Output = ();

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
        let this = self.get_mut();

        loop {
            if Pin::new(&mut this.timer).poll(cx).is_pending() {
                return Poll::Pending;
            }

            this.next += INTERVAL;
            this.advance();
            this.timer = Timer::at(this.next);
        }
    }
}
