use core::{
    future::Future,
    pin::{Pin, pin},
    sync::atomic::{AtomicU8, Ordering},
    task::{Context, Poll},
};

use embassy_time::{Duration, Instant, Timer};

use crate::drivers::{
    buttons::{Button, Buttons, Event},
    matrix::{Framebuffer, Matrix},
};

const P1_BRIGHTNESS: u8 = 100;
const P2_BRIGHTNESS: u8 = P1_BRIGHTNESS / 3;
const LIMIT_MAX_BRIGHTNESS: u8 = 80;
const WIN_BRIGHTNESS: u8 = 150;

const WIDTH: u8 = 7;
const HEIGHT: u8 = 6;
const SELECTED_DELTA: u8 = 2;
const SPAWN_X: u8 = WIDTH / 2;
const BASE_Y: usize = Framebuffer::HEIGHT - HEIGHT as usize - 1;
const SELECTED_Y: usize = BASE_Y - SELECTED_DELTA as usize;

// from math import sqrt
// STEPS = 8
// MAX = 255 / (sqrt(2) - 1) # = sqrt(2 * DELTA_S / A)
// print('    ' + ' '.join((f'{round(MAX * (sqrt(i+1) - sqrt(i)))},' for i in range(STEPS))))
const DROP_DURATIONS: [u8; (HEIGHT + SELECTED_DELTA - 1) as usize] =
    [255, 196, 165, 145, 131, 121, 112];

const _: () = {
    assert!((WIDTH + 1) as usize <= Framebuffer::WIDTH);
    assert!((HEIGHT + 1 + SELECTED_DELTA) as usize <= Framebuffer::HEIGHT);
};

struct Line {
    x: u8,
    y: u8,
    dx: i8,
    dy: i8,
    original_brightness: u8,
}

enum GameResult {
    Won(Line),
    Remis,
}

struct DropAnimation {
    next_instant: Instant,
    delta_y: u8,
}

impl DropAnimation {
    pub fn new() -> Self {
        Self {
            next_instant: Instant::now() + Duration::from_ticks(616),
            delta_y: 0,
        }
    }

    pub fn poll(&mut self, game: &Game) -> bool {
        if self.next_instant <= Instant::now() {
            self.matrix_el(game.selected).store(0, Ordering::Relaxed);
            self.delta_y += 1;
            self.matrix_el(game.selected)
                .store(game.current_player_brightness(), Ordering::Relaxed);

            if self.delta_y >= game.top_y[game.selected as usize] + SELECTED_DELTA {
                return true;
            }

            self.next_instant += Duration::from_ticks(DROP_DURATIONS[self.delta_y as usize] as u64);
        }

        false
    }

    #[inline(always)]
    fn matrix_el(&self, x: u8) -> &'static AtomicU8 {
        &Matrix::fb().canvas()[SELECTED_Y + self.delta_y as usize][x as usize]
    }
}

struct Game {
    top_y: [u8; WIDTH as usize],
    selected: u8,
    p1_turn: bool,
}

impl Game {
    pub fn new() -> Self {
        let game = Self {
            top_y: [HEIGHT; WIDTH as usize],
            selected: WIDTH / 2,
            p1_turn: true,
        };

        Matrix::fb().clear_all();
        game.draw_selected();

        game
    }

    pub fn drop(&mut self) -> DropAnimation {
        self.top_y[self.selected as usize] -= 1;

        DropAnimation::new()
    }

    pub fn move_right(&mut self) {
        self.move_right_test();
    }

    pub fn move_left(&mut self) {
        self.clear_selected();

        loop {
            if self.selected == 0 {
                self.selected = WIDTH - 1;
            } else {
                self.selected -= 1;
            }

            if self.top_y[self.selected as usize] > 0 {
                break;
            }
        }

        self.draw_selected();
    }

    fn move_right_test(&mut self) -> bool {
        let selected_start = self.selected;

        self.clear_selected();

        loop {
            if self.selected >= WIDTH - 1 {
                self.selected = 0;
            } else {
                self.selected += 1;
            }

            if self.top_y[self.selected as usize] > 0 {
                break;
            } else if self.selected == selected_start {
                return true;
            }
        }

        self.draw_selected();

        false
    }

    pub fn next_player(&mut self) -> Option<GameResult> {
        if let Some(a) = self.check_win() {
            Some(GameResult::Won(a))
        } else {
            self.p1_turn ^= true;
            self.selected = SPAWN_X - 1;

            if self.move_right_test() {
                Some(GameResult::Remis)
            } else {
                None
            }
        }
    }

    fn check_win(&self) -> Option<Line> {
        let x = self.selected as i8;
        let y = self.top_y[self.selected as usize] as i8;
        let p_brightness = self.current_player_brightness();

        // Number of same-player cells next to the last piece along (dx, dy).
        let count = |dx: i8, dy: i8| {
            let mut n = 0;
            while {
                let (nx, ny) = (x + dx * (n + 1), y + dy * (n + 1));
                (0..WIDTH as i8).contains(&nx)
                    && (0..HEIGHT as i8).contains(&ny)
                    && Matrix::fb().canvas()[(BASE_Y as i8 + ny) as usize][nx as usize]
                        .load(Ordering::Relaxed)
                        == p_brightness
            } {
                n += 1;
            }
            n
        };

        for (dx, dy) in [(1i8, 0i8), (0, 1), (1, 1), (-1, 1)] {
            let back = count(-dx, -dy);
            if count(dx, dy) + back + 1 >= 4 {
                // Flash the first four cells of the winning line.
                return Some(Line {
                    x: (x + (3 - back) * dx) as u8,
                    y: (BASE_Y as i8 + y + (3 - back) * dy) as u8,
                    dx,
                    dy,
                    original_brightness: p_brightness,
                });
            }
        }

        None
    }

    #[inline(always)]
    fn clear_selected(&self) {
        Matrix::fb().canvas()[SELECTED_Y][self.selected as usize].store(0, Ordering::Relaxed);
    }

    fn draw_selected(&self) {
        Matrix::fb().canvas()[SELECTED_Y][self.selected as usize]
            .store(self.current_player_brightness(), Ordering::Relaxed);
    }

    fn current_player_brightness(&self) -> u8 {
        if self.p1_turn {
            P1_BRIGHTNESS
        } else {
            P2_BRIGHTNESS
        }
    }
}

enum TaskState {
    Game(Game, Option<DropAnimation>),
    Score(GameResult),
}

struct Task {
    state: TaskState,
    limit_next: Instant,
    limit_inc: bool,
    flash_next: Instant,
    deadline: Instant,
    timer: Timer,
}

impl Task {
    fn new() -> Self {
        let now = Instant::now();
        Self {
            state: TaskState::Game(Game::new(), None),
            limit_next: now + Duration::from_millis(20),
            limit_inc: false,
            flash_next: now,
            deadline: now,
            timer: Timer::at(now),
        }
    }

    fn poll_task(&mut self, cx: &mut Context) -> Poll<()> {
        let event = pin!(Buttons::event());
        if let Poll::Ready(event) = event.poll(cx) {
            match &mut self.state {
                TaskState::Game(game, drop_animation) => {
                    if drop_animation.is_none() && event.pressed {
                        match event.button {
                            Button::Start | Button::Select => *drop_animation = Some(game.drop()),
                            Button::L => game.move_left(),
                            Button::R => game.move_right(),
                        }
                    }
                }
                TaskState::Score(_) => {
                    if event.pressed && matches!(event.button, Button::Start | Button::Select) {
                        return Poll::Ready(());
                    }
                }
            }
        }

        loop {
            let mut deadline = self.limit_next;
            match &self.state {
                TaskState::Game(_, Some(d)) => {
                    if d.next_instant < deadline {
                        deadline = d.next_instant;
                    }
                }
                TaskState::Score(GameResult::Won(_)) => {
                    if self.flash_next < deadline {
                        deadline = self.flash_next;
                    }
                }
                _ => {}
            }

            if self.deadline != deadline {
                self.deadline = deadline;
                self.timer = Timer::at(deadline);
            }
            if Pin::new(&mut self.timer).poll(cx).is_pending() {
                return Poll::Pending;
            }

            let now = Instant::now();
            self.poll_border(now);

            match &mut self.state {
                TaskState::Game(game, drop_animation) => {
                    if let Some(animation) = drop_animation {
                        if animation.poll(game) {
                            *drop_animation = None;
                            if let Some(res) = game.next_player() {
                                self.state = TaskState::Score(res);
                                self.flash_next = now + Duration::from_millis(500);
                            }
                        }
                    }
                }
                TaskState::Score(_) => {}
            }

            self.poll_flash(now);
        }
    }

    fn poll_border(&mut self, now: Instant) {
        if self.limit_next <= now {
            self.limit_next += Duration::from_millis(40);
            let mut brightness =
                Matrix::fb().canvas()[BASE_Y][WIDTH as usize].load(Ordering::Relaxed);

            // Let's not go down all the way to zero, thanks to gamma lut it looks very weid
            if brightness <= 50 {
                self.limit_inc = true;
                brightness = 50;
            } else if brightness >= LIMIT_MAX_BRIGHTNESS {
                self.limit_inc = false;
            }

            if self.limit_inc {
                brightness += 1;
            } else {
                brightness -= 1;
            }

            for row in Matrix::fb().canvas().iter() {
                row[WIDTH as usize].store(brightness, Ordering::Relaxed);
                row[(WIDTH + 1) as usize].store(brightness, Ordering::Relaxed);
            }

            for field in &Matrix::fb().canvas()[BASE_Y + HEIGHT as usize][..=(WIDTH + 1) as usize] {
                field.store(brightness, Ordering::Relaxed);
            }
        }
    }

    fn poll_flash(&mut self, now: Instant) {
        if let (TaskState::Score(GameResult::Won(line)), true) =
            (&self.state, self.flash_next <= now)
        {
            self.flash_next += Duration::from_millis(500);
            let brightness = if Matrix::fb()
                .try_load(line.x as usize, line.y as usize)
                .unwrap()
                == line.original_brightness
            {
                WIN_BRIGHTNESS
            } else {
                line.original_brightness
            };

            for i in 0..4 {
                Matrix::fb().store(
                    (line.x as usize).wrapping_sub_signed(i * line.dx as isize),
                    (line.y as usize).wrapping_sub_signed(i * line.dy as isize),
                    brightness,
                );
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
