use ch32_hal as hal;
use ch32_hal::Peri;
use ch32_hal::pac::USBPD;
use ch32_hal::pac::usbpd::vals::PortCcCe;
use ch32_hal::peripherals::{PC14, PC15};
use ch32_hal::usbpd::{Error as UsbpdError, InterruptHandler, Sop, UsbPdPhy};
use ch32_hal::{bind_interrupts, peripherals};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_sync::watch::Watch;
use embassy_time::Timer;
use usbpd::protocol_layer::message::data::request::{self, CurrentRequest, VoltageRequest};
use usbpd::protocol_layer::message::data::source_capabilities::{
    Augmented, PowerDataObject, SourceCapabilities,
};
use usbpd::sink::device_policy_manager::{DevicePolicyManager, Event};
use usbpd::sink::policy_engine::Sink;
use usbpd::timers::Timer as SinkTimer;
use usbpd::units::ElectricPotential;
use usbpd_traits::Driver as SinkDriver;

type MutexType = CriticalSectionRawMutex;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum PdoSummary {
    Fixed { mv: u16, ma: u16 },
    Pps { min_mv: u16, max_mv: u16, ma: u16 },
}

#[derive(Clone, PartialEq, Eq)]
pub enum PdStatus {
    Negotiating,
    Legacy5V,
    Ready(heapless::Vec<PdoSummary, 7>),
}

pub static PD_STATUS: Watch<MutexType, PdStatus, 1> = Watch::new_with(PdStatus::Negotiating);

fn publish_status(status: PdStatus) {
    PD_STATUS.sender().send_if_modified(|cur| {
        if cur.as_ref() != Some(&status) {
            *cur = Some(status.clone());
            true
        } else {
            false
        }
    });
}

impl PdStatus {
    pub fn from_source_capabilities(caps: &SourceCapabilities) -> Self {
        let mut pdos = heapless::Vec::new();
        for pdo in caps.pdos() {
            let summary = match pdo {
                PowerDataObject::FixedSupply(fixed) => Some(PdoSummary::Fixed {
                    mv: fixed.voltage().get_mv() as u16,
                    ma: fixed.max_current().get_ma() as u16,
                }),
                PowerDataObject::Augmented(Augmented::Spr(pps)) => Some(PdoSummary::Pps {
                    min_mv: pps.min_voltage().get_mv() as u16,
                    max_mv: pps.max_voltage().get_mv() as u16,
                    ma: pps.max_current().get_ma() as u16,
                }),
                _ => None,
            };
            if let Some(s) = summary {
                pdos.push(s).ok();
            }
        }
        Self::Ready(pdos)
    }
}

/// Format PD status/capabilities into a text summary
pub fn format_pd_summary(status: &PdStatus) -> heapless::String<75> {
    let mut out = heapless::String::new();
    let pdos = match status {
        PdStatus::Negotiating => {
            out.push_str("PD: negotiating").ok();
            return out;
        }
        PdStatus::Legacy5V => {
            out.push_str("PD: none (5000mV)").ok();
            return out;
        }
        PdStatus::Ready(pdos) if pdos.is_empty() => {
            out.push_str("PD: empty").ok();
            return out;
        }
        PdStatus::Ready(pdos) => pdos,
    };

    fn put(out: &mut heapless::String<75>, s: &str) -> Option<()> {
        out.push_str(s).ok()
    }
    fn put_num(out: &mut heapless::String<75>, v: u16) -> Option<()> {
        let mut buf = [0u8; 10];
        let digits = crate::util::itoa::utoa10(v as u32, &mut buf);
        // SAFETY: utoa10 only produces ASCII digits
        put(out, unsafe { core::str::from_utf8_unchecked(digits) })
    }

    for (i, pdo) in pdos.iter().enumerate() {
        let prev_len = out.len();
        let sep = if i == 0 { "" } else { " " };
        let ok = (|| {
            put(&mut out, sep)?;
            match pdo {
                PdoSummary::Fixed { mv, ma } => {
                    put_num(&mut out, *mv)?;
                    put(&mut out, "mV/")?;
                    put_num(&mut out, *ma)?;
                    put(&mut out, "mA")?;
                }
                PdoSummary::Pps { min_mv, max_mv, ma } => {
                    put(&mut out, "PPS:")?;
                    put_num(&mut out, *min_mv)?;
                    put(&mut out, "-")?;
                    put_num(&mut out, *max_mv)?;
                    put(&mut out, "mV/")?;
                    put_num(&mut out, *ma)?;
                    put(&mut out, "mA")?;
                }
            }
            Some(())
        })();
        if ok.is_none() {
            out.truncate(prev_len);
            break;
        }
    }
    out
}

bind_interrupts!(
    struct Irq {
        USBPD => InterruptHandler<peripherals::USBPD>;
    }
);

struct EmbassySinkTimer;

impl SinkTimer for EmbassySinkTimer {
    async fn after_millis(milliseconds: u64) {
        Timer::after_millis(milliseconds).await
    }
}

struct UsbpdSinkDriver<'d> {
    usbpd: UsbPdPhy<'d, peripherals::USBPD, hal::mode::Async>,
}

impl SinkDriver for UsbpdSinkDriver<'_> {
    async fn wait_for_vbus(&mut self) {
        // The sink policy engine is only running when attached. Therefore VBus is present.
    }

    async fn receive(&mut self, buffer: &mut [u8]) -> Result<usize, usbpd_traits::DriverRxError> {
        match self.usbpd.receive(buffer).await {
            Ok((Sop::Sop, size)) => Ok(size),
            Ok(_) => Err(usbpd_traits::DriverRxError::Discarded),
            Err(UsbpdError::HardReset) => Err(usbpd_traits::DriverRxError::HardReset),
            Err(_) => Err(usbpd_traits::DriverRxError::Discarded),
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

fn build_voltage_request(
    volt_mv: u32,
    source_capabilities: &SourceCapabilities,
) -> Option<request::PowerSource> {
    let potential = ElectricPotential::new_mv(volt_mv);
    request::PowerSource::new_pps(CurrentRequest::Highest, potential, source_capabilities)
        .or_else(|_| {
            request::PowerSource::new_fixed(
                CurrentRequest::Highest,
                VoltageRequest::Specific(potential),
                source_capabilities,
            )
        })
        .ok()
}

struct Device<'a> {
    voltage_request: &'a Signal<MutexType, u32>,
}

impl DevicePolicyManager for Device<'_> {
    async fn request(&mut self, source_capabilities: &SourceCapabilities) -> request::PowerSource {
        publish_status(PdStatus::from_source_capabilities(source_capabilities));
        request::PowerSource::new_fixed(
            CurrentRequest::Highest,
            VoltageRequest::Safe5V,
            source_capabilities,
        )
        .unwrap()
    }

    async fn get_event(&mut self, source_capabilities: &SourceCapabilities) -> Event {
        let volt = self.voltage_request.wait().await;
        match build_voltage_request(volt, source_capabilities) {
            Some(power_source) => Event::RequestPower(power_source),
            None => {
                // log::warn!("Unsupported PD voltage request: {} mV", volt);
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
) {
    let phy = UsbPdPhy::new_async(usbpd, pc14, pc15, Irq);
    while phy.detect_cc().is_err() {
        publish_status(PdStatus::Legacy5V);
        // log::info!("No CC detected (5V fallback)");
        Timer::after_millis(200).await;
    }
    publish_status(PdStatus::Negotiating);

    // Restore comparator threshold to 0.66V (detect_cc leaves it at 0.22V)
    // TODO should probably be fixed upstream?
    USBPD.port_cc1().modify(|w| w.set_cc_ce(PortCcCe::V0_66));
    USBPD.port_cc2().modify(|w| w.set_cc_ce(PortCcCe::V0_66));

    let driver = UsbpdSinkDriver { usbpd: phy };
    let device = Device { voltage_request };
    let mut sink: Sink<_, EmbassySinkTimer, _> = Sink::new(driver, device);
    // log::info!("Starting USB-PD sink policy engine...");
    loop {
        let _ = sink.run().await;
        publish_status(PdStatus::Legacy5V);
        Timer::after_secs(2).await;
    }
}
