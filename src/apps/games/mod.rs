use embassy_futures::select::select;
use embassy_time::Ticker;

use crate::{
    drivers::buttons::{Button, Buttons, Event},
    util::{
        itoa::utoa10,
        text::{self, TEXT_BRIGHTNESS, TEXT_DURATION},
    },
};

const HIGH_SCORE_TEXT: &[u8] = b" High Score: ";

mod border;

pub mod four_in_a_row;
pub mod pong;
pub mod snake;
pub mod tetris;

async fn show_score(has_won: bool, score: u32, high_score: u32) {
    let mut clock = Ticker::every(TEXT_DURATION);
    let scroll = if has_won {
        text::scroll(
            b"Herzlichen Gl\x82ckwunsch!",
            2 * TEXT_BRIGHTNESS,
            &mut clock,
        )
    } else {
        text::scroll(b"Game Over!", TEXT_BRIGHTNESS, &mut clock)
    };

    select(wait_for_start_or_select(), scroll).await;

    select(wait_for_start_or_select(), async {
        let mut itoa_buf = [0u8; 10];

        loop {
            text::scroll(&HIGH_SCORE_TEXT[5..], TEXT_BRIGHTNESS, &mut clock).await;
            text::scroll(utoa10(score, &mut itoa_buf), TEXT_BRIGHTNESS, &mut clock).await;
            text::scroll(HIGH_SCORE_TEXT, TEXT_BRIGHTNESS, &mut clock).await;
            text::scroll(
                utoa10(high_score, &mut itoa_buf),
                TEXT_BRIGHTNESS,
                &mut clock,
            )
            .await;
        }
    })
    .await;
}

async fn wait_for_start_or_select() {
    while !matches!(
        Buttons::event().await,
        Event {
            button: Button::Start | Button::Select,
            pressed: true
        }
    ) {}
}

#[derive(Clone, Copy)]
pub enum Game {
    Tetris,
    Snake,
    Pong,
    FourInARow,
}

impl Game {
    pub const fn to_str(self) -> &'static [u8] {
        match self {
            Self::Tetris => b" Tetris",
            Self::Snake => b" Snake",
            Self::Pong => b" Pong",
            Self::FourInARow => b" FourInARow",
        }
    }

    pub const fn high_score_index(self) -> usize {
        match self {
            Self::Tetris => 0,
            Self::Snake => 1,
            _ => panic!("No high score for this game"),
        }
    }

    pub async fn run(self) {
        match self {
            Self::Tetris => tetris::run().await,
            Self::Snake => snake::run().await,
            Self::Pong => pong::run().await,
            Self::FourInARow => four_in_a_row::run().await,
        }
    }
}
