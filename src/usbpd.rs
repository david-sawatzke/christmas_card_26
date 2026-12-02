use ch32_hal as hal;
use ch32_hal::Peri;
use ch32_hal::pac::USBPD;
use ch32_hal::peripherals::{PC14, PC15};
use ch32_hal::println;
use ch32_hal::usbpd::{Error as UsbpdError, InterruptHandler, Sop, UsbPdPhy};
use ch32_hal::{bind_interrupts, peripherals};
use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::Timer;
use usbpd::protocol_layer::message::data::request::{self, CurrentRequest, VoltageRequest};
use usbpd::protocol_layer::message::data::source_capabilities::SourceCapabilities;
use usbpd::sink::device_policy_manager::{DevicePolicyManager, Event};
use usbpd::sink::policy_engine::Sink;
use usbpd::timers::Timer as SinkTimer;
use usbpd::units::ElectricPotential;
use usbpd_traits::Driver as SinkDriver;

type MutexType = CriticalSectionRawMutex;

bind_interrupts!(
    struct Irq {
        USBPD => InterruptHandler<peripherals::USBPD>;
    }
);

pub struct AvailablePower {
    pub power: u32, // In mV
}

fn print_source_capability(
    pdo: &usbpd::protocol_layer::message::data::source_capabilities::PowerDataObject,
) {
    match pdo {
        usbpd::protocol_layer::message::data::source_capabilities::PowerDataObject::FixedSupply(fixed) => {
            log::info!(
                "PDO: Fixed - {} mV, {} mA",
                fixed.voltage().get_mv(),
                fixed.max_current().get_ma()
            );
        }
        usbpd::protocol_layer::message::data::source_capabilities::PowerDataObject::VariableSupply(variable) => {
            log::info!(
                "PDO: Variable - {}-{} mV, {} mA",
                variable.min_voltage().get_mv(),
                variable.max_voltage().get_mv(),
                variable.max_current().get_ma()
            );
        }
        usbpd::protocol_layer::message::data::source_capabilities::PowerDataObject::Augmented(augmented) => {
            match augmented {
                usbpd::protocol_layer::message::data::source_capabilities::Augmented::Spr(pps) => {
                    log::info!(
                        "PDO: PPS - {}-{} mV, {} mA",
                        pps.min_voltage().get_mv(),
                        pps.max_voltage().get_mv(),
                        pps.max_current().get_ma()
                    );
                }
                _ => {
                    log::info!("PDO: Augmented - Other");
                }
            }
        }
        _ => {
            log::info!("PDO: Other");
        }
    }
}

struct EmbassySinkTimer {}

impl SinkTimer for EmbassySinkTimer {
    async fn after_millis(milliseconds: u64) {
        Timer::after_millis(milliseconds).await
    }
}

struct UsbpdSinkDriver<'d> {
    usbpd: UsbPdPhy<'d, peripherals::USBPD, hal::mode::Async>,
}

impl<'d> UsbpdSinkDriver<'d> {
    fn new(usbpd: UsbPdPhy<'d, peripherals::USBPD, hal::mode::Async>) -> Self {
        Self { usbpd }
    }
}

impl SinkDriver for UsbpdSinkDriver<'_> {
    async fn wait_for_vbus(&mut self) {
        // The sink policy engine is only running when attached. Therefore VBus is present.
    }

    async fn receive(&mut self, buffer: &mut [u8]) -> Result<usize, usbpd_traits::DriverRxError> {
        match self.usbpd.receive(buffer).await {
            Ok((Sop::Sop, size)) => Ok(size),
            Ok(_) => Err(usbpd_traits::DriverRxError::Discarded),
            Err(e) => match e {
                UsbpdError::HardReset => Err(usbpd_traits::DriverRxError::HardReset),
                UsbpdError::Rejected => Err(usbpd_traits::DriverRxError::Discarded),
                _ => Err(usbpd_traits::DriverRxError::Discarded),
            },
        }
    }

    async fn transmit(&mut self, data: &[u8]) -> Result<(), usbpd_traits::DriverTxError> {
        self.usbpd.transmit(data).await.map_err(|e| match e {
            UsbpdError::HardReset => usbpd_traits::DriverTxError::HardReset,
            _ => usbpd_traits::DriverTxError::Discarded,
        })
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), usbpd_traits::DriverTxError> {
        self.usbpd.transmit_hardreset().await.map_err(|e| match e {
            UsbpdError::HardReset => usbpd_traits::DriverTxError::HardReset,
            _ => usbpd_traits::DriverTxError::Discarded,
        })
    }
}

struct Device<'a> {
    // One channel to send new voltage requests to the DevicePolicyManager
    voltage_request: &'a Signal<MutexType, u32>,
    // One channel to contain the PSU features
    // TODO availablepower is wrong and not useful
    capabilities: &'a Mutex<MutexType, Option<AvailablePower>>, // pub source_capabilites: Signal</*mutex*/, /*todo*/>,

                                                                // TODO is this correct here? One mutex field containing the current state
}

impl DevicePolicyManager for Device<'_> {
    async fn request(&mut self, source_capabilities: &SourceCapabilities) -> request::PowerSource {
        request::PowerSource::new_fixed(
            request::CurrentRequest::Highest,
            request::VoltageRequest::Safe5V,
            source_capabilities,
        )
        .unwrap()
    }

    async fn get_event(&mut self, source_capabilities: &SourceCapabilities) -> Event {
        println!("DevicePolicyManager: Waiting for events...");
        // for (_, pdo) in source_capabilities.pdos().iter().enumerate() {
        // print_source_capability(pdo);
        // }
        let volt = self.voltage_request.wait().await;
        let potential = ElectricPotential::new_mv(volt);

        let power_request =
            if request::PowerSource::find_augmented_pdo(source_capabilities, potential).is_some() {
                request::PowerSource::new_pps(
                    request::CurrentRequest::Highest,
                    potential,
                    source_capabilities,
                )
            } else {
                request::PowerSource::new_fixed(
                    request::CurrentRequest::Highest,
                    request::VoltageRequest::Specific(potential),
                    source_capabilities,
                )
            };

        match power_request {
            Ok(power_source) => Event::RequestPower(power_source),
            Err(e) => {
                // TODO what do we do here?
                Event::None
            }
        }
    }
}

pub async fn pd_engine(
    usbpd: Peri<'static, hal::peripherals::USBPD>,
    pc14: Peri<'static, PC14>,
    pc15: Peri<'static, PC15>,

    voltage_request: &Signal<MutexType, u32>,
    capabilities: &Mutex<MutexType, Option<AvailablePower>>,
) {
    let mut phy = UsbPdPhy::new_async(usbpd, pc14, pc15, Irq);
    if phy.detect_cc().is_err() {
        // Note that we're running on 5V somewhere
        return;
    }

    let device = Device {
        voltage_request,
        capabilities,
    };
    let driver = UsbpdSinkDriver::new(phy);
    let mut sink: Sink<_, EmbassySinkTimer, _> = Sink::new(driver, device);
    println!("Starting USB-PD sink policy engine...");
    let _ = sink.run().await;
    println!("Sink policy engine exited unexpectedly");
    loop {
        Timer::after_millis(1000).await;
    }
}
