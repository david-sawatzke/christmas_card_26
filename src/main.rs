#![no_std]
#![no_main]

mod drivers;
mod pioc;
mod util;
mod usbpd;

use ch32_hal as hal;
use ch32_hal::usbpd::UsbPdPhy;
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

type MutexType = CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_sync::mutex::Mutex;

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

    let voltage_request = Signal::<MutexType, u32>::new();
    let capabilities = Mutex::<MutexType, _>::new(None);
    //
    let pd_fut = usbpd::pd_engine(p.USBPD, p.PC14, p.PC15, &voltage_request, &capabilities);
    delay.delay_ms(10);
    hal::println!("Hello from ch32-hal!");
    hal::println!("Hello from ch32-hal!");
    hal::println!("Hello from ch32-hal!");
    hal::println!("Hello from ch32-hal!");
    //pioc.configure();

    let mut ep_buffers: [EndpointDataBuffer512; 8] = core::array::from_fn(|_| EndpointDataBuffer512::default());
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
    let mut logger_state = State::new();

    let mut builder = Builder::new(
        driver,
        config,
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut [],
        &mut control_buf,
    );
    // Create classes on the builder.
    let mut class = CdcAcmClass::new(&mut builder, &mut state, 64);

    let mut logger_class = CdcAcmClass::new(&mut builder, &mut logger_state, 64);
    let log_fut = embassy_usb_logger::with_class!(1024, log::LevelFilter::Info, logger_class);
    let mut usb = builder.build();

    let usb_fut = usb.run();
    let read_fut = async {
        loop {
        log::info!("Read bits {:x}", pioc.periph.data_exch().read());
        pin.set_high();
        Timer::after_millis(1000).await;
        pin.set_low();
        Timer::after_millis(1000).await;
        }

    };
    let echo_fut = async {
        loop {
            class.wait_connection().await;
            log::info!("Connected");
            let _ = echo(&mut class).await;
            log::info!("Disconnected");
        }
    };
    hal::println!("loop");
    join(join(usb_fut, join(echo_fut, log_fut)), join(read_fut, pd_fut)).await;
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
