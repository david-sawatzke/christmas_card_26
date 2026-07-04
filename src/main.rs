#![no_std]
#![no_main]
use ch32_hal as hal;
use hal::gpio::{AnyPin, Level, Output, Pin};
use hal::println;
use hal::Peri;

#[qingke_rt::entry]
fn main() -> ! {
    loop {}
}
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    println!("panic: {:?}", _info);
    loop {}
}
