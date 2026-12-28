use core::{
    future::Future,
    pin::{Pin, pin},
    sync::atomic::Ordering,
    task::{Context, Poll},
};

use embassy_time::{Duration, Instant, Timer};

use super::border::Border;

use crate::drivers::{
    buttons::{Button, Buttons, Event},
    matrix::{self, Framebuffer, Matrix},
};

const SCORE_BRIGHTNESS: u8 = 64;
const END_SCORE_BRIGHTNESS: u8 = 96;
const PADDLE_BRIGHTNESS: u8 = 32;
const BALL_BRIGHTNESS: u8 = 96;

const RESET_PAUSE_DURATION: Duration = Duration::from_millis(1500);
const INITIAL_DURATION: Duration = Duration::from_millis(200);
const PLAYFIELD_WIDTH: i8 = 8;

const LEFT_BORDER_WIDTH: usize = Framebuffer::WIDTH - PLAYFIELD_WIDTH as usize;
const PLAYFIELD_X_MIN: i8 = LEFT_BORDER_WIDTH as i8;
const PLAYFIELD_X_MAX: i8 = Framebuffer::WIDTH as i8 - 1;

const _: () = {
    assert!(Framebuffer::WIDTH <= i8::MAX as usize);
    assert!(Framebuffer::HEIGHT <= i8::MAX as usize);
};

struct Ball {
    pub x: i8,
    pub y: i8,
    pub x_dir: i8,
    pub y_dir: i8,
}

impl Ball {
    pub const fn with_y_dir(y_dir: i8) -> Self {
        Self {
            x: PLAYFIELD_X_MIN + (PLAYFIELD_WIDTH - 1) / 2,
            y: (Framebuffer::HEIGHT as i8 - 1) / 2,
            x_dir: 0,
            y_dir,
        }
    }

    pub const fn new() -> Self {
        Self::with_y_dir(1)
    }

    pub fn advance(&mut self) {
        if (self.x == PLAYFIELD_X_MIN && self.x_dir < 0)
            || (self.x == PLAYFIELD_X_MAX && self.x_dir > 0)
        {
            self.x_dir = -self.x_dir;
        }

        self.x += self.x_dir;
        self.y += self.y_dir;
    }

    pub fn draw(&self, fb: &Framebuffer) {
        fb.store(self.x as usize, self.y as usize, BALL_BRIGHTNESS);
    }
}

struct Player<const TOP: bool> {
    pub misses: u8,
    paddle_x: i8,
}

impl<const TOP: bool> Player<TOP> {
    const PADDLE_LEN: i8 = 3;
    const PADDLE_OVERSHOOT: i8 = 1;
    const PADDLE_X_MIN: i8 = PLAYFIELD_X_MIN - Self::PADDLE_OVERSHOOT;
    const PADDLE_X_MAX: i8 = PLAYFIELD_X_MAX - Self::PADDLE_LEN + 1 + Self::PADDLE_OVERSHOOT;
    const PADDLE_X_INITIAL: i8 = PLAYFIELD_X_MIN + (PLAYFIELD_WIDTH - Self::PADDLE_LEN) / 2;
    const PADDLE_Y: i8 = if TOP { 0 } else { Framebuffer::HEIGHT as i8 - 1 };

    pub const fn new() -> Self {
        Self {
            misses: 0,
            paddle_x: Self::PADDLE_X_INITIAL,
        }
    }

    pub fn collide_ball(&mut self, ball: &mut Ball) -> CollideResult {
        if ball.y == Self::PADDLE_Y {
            let delta = ball.x - self.paddle_x;

            if (0..=Self::PADDLE_LEN - 1).contains(&delta) {
                ball.x_dir = if delta == 0 {
                    -1
                } else if delta == Self::PADDLE_LEN - 1 {
                    1
                } else {
                    0
                };
                ball.y_dir = -ball.y_dir;

                CollideResult::Hit
            } else {
                *ball = Ball::with_y_dir(if TOP { 1 } else { -1 });
                self.misses += 1;

                CollideResult::Missed
            }
        } else {
            CollideResult::None
        }
    }

    pub fn move_paddle(&mut self, val: i8) {
        self.paddle_x = (self.paddle_x + val).clamp(Self::PADDLE_X_MIN, Self::PADDLE_X_MAX);
    }

    pub fn reset_paddle(&mut self) {
        self.paddle_x = Self::PADDLE_X_INITIAL;
    }

    pub fn draw_paddle(&self, fb: &Framebuffer) {
        let row = &fb.canvas()[Self::PADDLE_Y as usize];

        for x in self.paddle_x..(self.paddle_x + Self::PADDLE_LEN) {
            if let Ok(x) = usize::try_from(x)
                && x >= LEFT_BORDER_WIDTH
                && let Some(field) = row.get(x)
            {
                field.store(PADDLE_BRIGHTNESS, Ordering::Relaxed);
            }
        }
    }

    pub fn draw_score(&self, fb: &Framebuffer, brightness: u8) {
        let row = &fb.canvas()[if TOP {
            Framebuffer::HEIGHT.div_ceil(2)
        } else {
            (Framebuffer::HEIGHT - 2) / 2
        }];

        for field in row.iter().take(self.misses as usize) {
            field.store(brightness, Ordering::Relaxed);
        }
    }
}

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
enum CollideResult {
    Missed,
    Hit,
    None,
}

impl CollideResult {
    pub fn or(self, f: impl FnOnce() -> Self) -> Self {
        if self == Self::None { f() } else { self }
    }
}

struct Game {
    ball: Ball,
    pub top: Player<true>,
    pub bottom: Player<false>,
}

impl Game {
    const SCORE_MAX: u8 = Framebuffer::WIDTH as u8;

    pub const fn new() -> Self {
        Self {
            ball: Ball::new(),
            top: Player::new(),
            bottom: Player::new(),
        }
    }

    pub fn advance(&mut self) -> CollideResult {
        let res = self.top.collide_ball(&mut self.ball)
            .or(|| self.bottom.collide_ball(&mut self.ball));

        if res == CollideResult::Missed {
            self.top.reset_paddle();
            self.bottom.reset_paddle();
        } else {
            self.ball.advance();
        }

        res
    }

    pub fn has_ended(&self) -> bool {
        self.top.misses == Self::SCORE_MAX || self.bottom.misses == Self::SCORE_MAX
    }

    pub fn draw_score(&self, fb: &Framebuffer, brightness: u8, border: &Border) {
        fb.clear_all();
        border.draw(fb);
        self.top.draw_score(fb, brightness);
        self.bottom.draw_score(fb, brightness);
    }

    pub fn draw(&self, fb: &Framebuffer, border: &Border) {
        self.draw_score(fb, SCORE_BRIGHTNESS, border);
        self.top.draw_paddle(fb);
        self.bottom.draw_paddle(fb);
        self.ball.draw(fb);
    }
}

#[derive(Clone, Copy)]
enum TaskState {
    Playing(Instant, u32),
    Score(Instant),
}

struct Task {
    game: Game,
    border: Border,
    state: TaskState,
    deadline: Instant,
    timer: Timer,
}

impl Task {
    fn new() -> Self {
        const {
            assert!(INITIAL_DURATION.as_ticks() <= u32::MAX as u64);
        }
        let now = Instant::now();
        let next_tick = now + RESET_PAUSE_DURATION;
        let task = Self {
            game: Game::new(),
            border: Border::left([
                (Framebuffer::HEIGHT - 2) / 2,
                Framebuffer::HEIGHT.div_ceil(2),
            ]),
            state: TaskState::Playing(next_tick, INITIAL_DURATION.as_ticks() as u32),
            deadline: next_tick,
            timer: Timer::at(next_tick),
        };
        task.draw();
        task
    }

    fn draw(&self) {
        let fb = Matrix::fb();
        match self.state {
            TaskState::Playing(..) => self.game.draw(fb, &self.border),
            TaskState::Score(_) => self.game.draw_score(fb, END_SCORE_BRIGHTNESS, &self.border),
        }
    }

    fn poll_task(&mut self, cx: &mut Context) -> Poll<()> {
        let event = pin!(Buttons::event());
        if let Poll::Ready(Event {
            pressed: true,
            button,
        }) = event.poll(cx)
            && matches!(self.state, TaskState::Playing(..))
        {
            match button {
                Button::Select => self.game.top.move_paddle(-1),
                Button::Start => self.game.top.move_paddle(1),
                Button::L => self.game.bottom.move_paddle(-1),
                Button::R => self.game.bottom.move_paddle(1),
            }
            self.draw();
        }

        loop {
            let _ = Pin::new(&mut self.border).poll(cx);
            let mut deadline = self.border.next_instant();
            deadline = deadline.min(match self.state {
                TaskState::Playing(next_tick, _) => next_tick,
                TaskState::Score(until) => until,
            });

            if self.deadline != deadline {
                self.deadline = deadline;
                self.timer = Timer::at(deadline);
            }
            if Pin::new(&mut self.timer).poll(cx).is_pending() {
                self.border.draw(Matrix::fb());
                return Poll::Pending;
            }

            let now = Instant::now();
            match self.state {
                TaskState::Playing(mut next_tick, mut ticks) => {
                    if next_tick <= now {
                        let result = self.game.advance();
                        if result == CollideResult::Missed && self.game.has_ended() {
                            self.state = TaskState::Score(now + Duration::from_secs(5));
                        } else {
                            next_tick += match result {
                                CollideResult::Missed => {
                                    ticks = INITIAL_DURATION.as_ticks() as u32;
                                    RESET_PAUSE_DURATION
                                }
                                CollideResult::Hit => {
                                    const {
                                        assert!(
                                            matrix::FRAME_DURATION.as_ticks() <= u32::MAX as u64
                                        );
                                    }
                                    ticks = (((ticks << 5) - ticks) >> 5)
                                        .max(matrix::FRAME_DURATION.as_ticks() as u32);
                                    Duration::from_ticks(ticks as u64)
                                }
                                CollideResult::None => Duration::from_ticks(ticks as u64),
                            };
                            self.state = TaskState::Playing(next_tick, ticks);
                        }
                        self.draw();
                    }
                }
                TaskState::Score(until) => {
                    if until <= now {
                        return Poll::Ready(());
                    }
                }
            }
        }
    }
}

impl Future for Task {
    type Output = ();

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
        self.get_mut().poll_task(cx)
    }
}

pub fn run() -> impl Future<Output = ()> {
    Task::new()
}
