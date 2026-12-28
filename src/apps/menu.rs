use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Ticker};

use crate::{
    apps::{games::Game, psu},
    drivers::{
        buttons::{Button, Buttons, Event},
        ws2812::Color,
    },
    util::{
        rand::WhiteNoiseGenerator,
        text::{self, TEXT_BRIGHTNESS, TEXT_DURATION},
        ws2812::{FilteredWs2812, HUETABLE},
    },
};

#[derive(Clone, Copy)]
enum Entry {
    Game(Game),
    Psu,
}

const ENTRIES: [Entry; 5] = [
    Entry::Game(Game::Tetris),
    Entry::Game(Game::Snake),
    Entry::Game(Game::Pong),
    Entry::Game(Game::FourInARow),
    Entry::Psu,
];

async fn reactive_leds(filt_ws2812: &mut FilteredWs2812<'_>) -> ! {
    let mut clock = Ticker::every(Duration::from_millis(10));
    let mut noisegen = WhiteNoiseGenerator::new();

    loop {
        let leds = filt_ws2812.target_mut();

        for (idx, btn) in [
            (0, Button::R),
            (2, Button::Start),
            (3, Button::Select),
            (5, Button::L),
        ] {
            let led = &mut leds[idx];
            if Buttons::get(btn) {
                if *led == Color::new(0, 0, 0) {
                    let ang = noisegen.rand8() as usize;
                    led.set_r(HUETABLE[(ang + 85) % HUETABLE.len()]);
                    led.set_g(HUETABLE[ang % HUETABLE.len()]);
                    led.set_b(HUETABLE[(ang + 170) % HUETABLE.len()]);
                }
            } else {
                *led = Color::new(0, 0, 0);
            }
        }

        filt_ws2812.update().await;
        clock.next().await;
    }
}

pub async fn run(filt_ws2812: &mut FilteredWs2812<'_>) {
    let leds = filt_ws2812.target_mut();
    leds[1] = Color::new(0, 0, 0);
    leds[4] = Color::new(0, 0, 0);

    let entry = match select(
        async {
            let mut idx = 0;

            loop {
                let entry = ENTRIES[idx];
                let label = match entry {
                    Entry::Game(game) => game.to_str(),
                    Entry::Psu => b" PSU",
                };
                let mut clock = Ticker::every(TEXT_DURATION);

                if let Either::First(Event {
                    pressed: true,
                    button,
                }) = select(
                    Buttons::event(),
                    text::scroll(label, TEXT_BRIGHTNESS, &mut clock),
                )
                .await
                {
                    match button {
                        Button::Start => return Some(entry),
                        Button::Select => idx = (idx + 1) % ENTRIES.len(),
                        Button::L => return None,
                        Button::R => idx = (idx + ENTRIES.len() - 1) % ENTRIES.len(),
                    }
                }
            }
        },
        reactive_leds(filt_ws2812),
    )
    .await
    {
        Either::First(Some(entry)) => entry,
        Either::First(None) => return,
        Either::Second(never) => never,
    };

    match entry {
        Entry::Game(game) => {
            select(game.run(), reactive_leds(filt_ws2812)).await;
        }
        Entry::Psu => psu::run(filt_ws2812).await,
    }
}
