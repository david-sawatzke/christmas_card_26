#![no_std]
#![no_main]

mod drivers;
mod pioc;
mod util;

use ch32_hal as hal;
use hal::gpio::{AnyPin, Level, Output, Pin};
use hal::println;
use hal::Peri;
use pioc::Pioc;

#[qingke_rt::entry]
fn main() -> ! {
    hal::debug::SDIPrint::enable();

    let p = hal::init(Default::default());
    let mut delay = hal::delay::Delay;
    let mut pin = Output::new(p.PB12, Level::Low, Default::default());
    let mut pioc = Pioc {
        periph: hal::pac::PIOC,
    };
    hal::println!("Hello from ch32-hal!");
    pioc.configure();

    loop {
        hal::println!("Read bits {:x}", pioc.periph.data_exch().read());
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
