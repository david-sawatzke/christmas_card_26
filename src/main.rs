#![no_std]
#![no_main]

mod drivers;
mod pioc;
mod util;

use ch32_hal as hal;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_time::{Duration, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::driver::EndpointError;
use embassy_usb::Builder;
use hal::gpio::{AnyPin, Level, Output, Pin};
use hal::println;
use hal::usb::EndpointDataBuffer512;
use hal::usbfs::{Driver, Instance};
use hal::Peri;
use hal::{bind_interrupts, peripherals};
use pioc::Pioc;

bind_interrupts!(struct Irqs {
    USBFS => hal::usbfs::InterruptHandler<peripherals::USBFS>;
});

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(_spawner: Spawner) {
    hal::debug::SDIPrint::enable();

    let p = hal::init(Default::default());
    let mut delay = hal::delay::Delay;
    let mut pin = Output::new(p.PB12, Level::Low, Default::default());
    let mut pioc = Pioc {
        periph: hal::pac::PIOC,
    };
    hal::println!("Hello from ch32-hal!");
    pioc.configure();

    let mut ep_buffers: [EndpointDataBuffer512; 4] = core::array::from_fn(|_| EndpointDataBuffer512::default());
    let driver = Driver::new(p.USBFS, p.PC17, p.PC16, &mut ep_buffers);

    let mut config = embassy_usb::Config::new(0xc0de, 0xcafe);
    config.manufacturer = Some("ch32-rs");
    config.product = Some("CH32X035 USB serial");
    config.serial_number = Some("12345678");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    config.device_class = 0x02;
    config.device_sub_class = 0x02;
    config.device_protocol = 0x00;
    config.composite_with_iads = false;

    let mut config_descriptor = [0; 256];
    let mut bos_descriptor = [0; 256];
    let mut control_buf = [0; 64];
    let mut state = State::new();

    let mut builder = Builder::new(
        driver,
        config,
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut [],
        &mut control_buf,
    );

    let mut class = CdcAcmClass::new(&mut builder, &mut state, 64);
    let mut usb = builder.build();

    let usb_fut = usb.run();
    let echo_fut = async {
        loop {
            class.wait_connection().await;
            let _ = echo(&mut class).await;

        }
    };
    let read_fut = async {
        loop {

        hal::println!("Read bits {:x}", pioc.periph.data_exch().read());
        pin.set_high();
        Timer::after_millis(1000).await;
        pin.set_low();
        Timer::after_millis(1000).await;
        }

    };
    join(join(usb_fut, echo_fut), read_fut).await;
}

struct Disconnected;

impl From<EndpointError> for Disconnected {
    fn from(val: EndpointError) -> Self {
        match val {
            EndpointError::BufferOverflow => panic!("Buffer overflow"),
            EndpointError::Disabled => Disconnected,
        }
    }
}

async fn echo<'d, T: Instance + 'd, const NR_EP: usize, const SIZE: usize>(
    class: &mut CdcAcmClass<'d, Driver<'d, T, NR_EP, SIZE>>,
) -> Result<(), Disconnected> {
    let mut buf = [0; 64];
    loop {
        let n = class.read_packet(&mut buf).await?;
        class.write_packet(&buf[..n]).await?;
    }
}

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    println!("panic: {:?}", _info);
    loop {}
}
