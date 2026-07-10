#![no_std]
#![no_main]

use ch32_hal as hal;
use hal::gpio::{AnyPin, Level, Output, Pin};
use hal::println;
use hal::Peri;

#[qingke_rt::entry]
fn main() -> ! {
    let p = hal::init(Default::default());
    let mut delay = hal::delay::Delay;
    let mut pin = Output::new(p.PB12, Level::Low, Default::default());

    loop {
        delay.delay_ms(1000);
        pin.set_high();
        delay.delay_ms(1000);
        pin.set_low();
    }
}
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    println!("panic: {:?}", _info);
    loop {}
}
