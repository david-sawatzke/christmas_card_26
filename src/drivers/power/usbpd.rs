use crate::drivers::power::{self, POWER};
use crate::util::itoa::utoa10;
use crate::util::sync::Event as SyncEvent;
use ch32_hal as hal;
use ch32_hal::Peri;
use ch32_hal::pac::usbpd::vals::PortCcCe;
use ch32_hal::peripherals::{PC14, PC15};
use ch32_hal::usbpd::{Error as UsbpdError, InterruptHandler, Sop, UsbPdPhy};
use ch32_hal::{bind_interrupts, peripherals};
use core::cell::RefCell;
use core::ops::Deref;
use embassy_time::Timer;
use usbpd::protocol_layer::message::data::request;
use usbpd::protocol_layer::message::data::source_capabilities::{
    Augmented, PowerDataObject, SourceCapabilities,
};
use usbpd::sink::device_policy_manager::{DevicePolicyManager, Event};
use usbpd::sink::policy_engine::Sink;
use usbpd::timers::Timer as SinkTimer;
use usbpd_traits::Driver as SinkDriver;

// The source limits the total current, including the card's own draw.
// Add 50 mA on top of the requested current to roughly account for our own overhead.
const CARD_MA: u16 = 50;
pub const DEFAULT_MA: u16 = 500;

#[derive(Clone, Copy, PartialEq, Eq, Default)]
pub struct Pdo {
    pub pos: u8,
    pub pps: bool,
    pub lo: u16,
    pub hi: u16,
    pub ma: u16,
}

#[derive(Clone, Copy, PartialEq, Eq, Default)]
pub struct Caps {
    pdos: [Pdo; 7],
    len: u8,
}

impl Deref for Caps {
    type Target = [Pdo];

    fn deref(&self) -> &[Pdo] {
        &self.pdos[..self.len as usize]
    }
}

pub fn select_pdo(caps: &[Pdo], mv: u16, sticky: Option<u8>) -> Option<Pdo> {
    if let Some(pos) = sticky
        && let Some(p) = caps.iter().copied().find(|p| p.pps && p.pos == pos)
        && p.lo <= mv
        && mv <= p.hi
    {
        return Some(p);
    }

    let mut best: Option<Pdo> = None;
    for &p in caps {
        if p.lo <= mv && mv <= p.hi {
            best = match best {
                Some(b) if (b.pps, b.ma, b.hi) >= (p.pps, p.ma, p.hi) => Some(b),
                _ => Some(p),
            };
        }
    }
    best
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Status {
    Negotiating,
    Legacy5V,
    Ready(Caps),
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Target {
    Safe5V,
    Psu { mv: u16, ma: u16 },
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct Contract {
    pos: u8,
    target: Target,
}

struct State {
    status: Status,
    target: Target,
    contract: Option<Contract>,
    inflight: Option<Target>,
}

impl State {
    fn caps(&self) -> &[Pdo] {
        match &self.status {
            Status::Ready(caps) => caps,
            _ => &[],
        }
    }
}

struct StateCell(RefCell<State>);

// SAFETY: USBPD is only accessed cooperatively from block_on, never from an ISR.
unsafe impl Sync for StateCell {}

pub static USBPD: Usbpd = Usbpd::new();

pub struct Usbpd {
    state: StateCell,
    pd_changed: SyncEvent,
    target_changed: SyncEvent,
}

impl Usbpd {
    pub const fn new() -> Self {
        Self {
            state: StateCell(RefCell::new(State {
                status: Status::Negotiating,
                target: Target::Safe5V,
                contract: None,
                inflight: None,
            })),
            pd_changed: SyncEvent::new(),
            target_changed: SyncEvent::new(),
        }
    }

    fn set_status(&self, status: Status) {
        let mut s = self.state.0.borrow_mut();
        if s.status != status {
            s.status = status;
            self.pd_changed.trigger();
        }
    }

    fn set_target(&self, want: Target) {
        let mut s = self.state.0.borrow_mut();
        if s.target != want {
            s.target = want;
            self.target_changed.trigger();
        }
    }

    pub async fn status_changed(&self) {
        self.pd_changed.wait().await;
    }

    pub fn request(&self, mv: u16, ma: u16) {
        self.set_target(Target::Psu {
            mv: mv.max(power::MV_MIN),
            ma,
        });
    }

    pub fn request_safe_5v(&self) {
        self.set_target(Target::Safe5V);
    }

    pub fn active_pos(&self) -> Option<u8> {
        self.state.0.borrow().contract.map(|c| c.pos)
    }

    pub fn settled(&self) -> bool {
        let s = self.state.0.borrow();
        match s.status {
            Status::Legacy5V => true,
            Status::Negotiating => false,
            Status::Ready(_) => {
                s.inflight.is_none() && s.contract.is_some_and(|c| c.target == s.target)
            }
        }
    }

    pub fn caps(&self) -> Caps {
        match self.state.0.borrow().status {
            Status::Ready(caps) => caps,
            _ => Caps::default(),
        }
    }

    pub fn format_summary<'a>(&self, buf: &'a mut [u8; 75]) -> &'a str {
        let caps = match self.state.0.borrow().status {
            Status::Negotiating => return "PD: negotiating",
            Status::Legacy5V => return "PD: none (5000mV)",
            Status::Ready(caps) if caps.is_empty() => return "PD: empty",
            Status::Ready(caps) => caps,
        };

        let mut len = 0;
        for (i, p) in caps.iter().enumerate() {
            let mut tmp = [0u8; 10];
            let mut cur = len;
            let mut write = |s: &[u8]| -> Option<()> {
                let end = cur + s.len();
                buf.get_mut(cur..end)?.copy_from_slice(s);
                cur = end;
                Some(())
            };
            let ok = (|| {
                if i != 0 {
                    write(b" ")?;
                }
                if p.pps {
                    write(b"PPS:")?;
                    write(utoa10(p.lo as u32, &mut tmp))?;
                    write(b"-")?;
                    write(utoa10(p.hi as u32, &mut tmp))?;
                } else {
                    write(utoa10(p.lo as u32, &mut tmp))?;
                }
                write(b"mV/")?;
                write(utoa10(p.ma as u32, &mut tmp))?;
                write(b"mA")
            })();
            if ok.is_none() {
                break;
            }
            len = cur;
        }

        // SAFETY: only ASCII literals and digits are written into buf.
        unsafe { core::str::from_utf8_unchecked(&buf[..len]) }
    }

    pub async fn pd_engine(
        &self,
        usbpd: Peri<'static, hal::peripherals::USBPD>,
        pc14: Peri<'static, PC14>,
        pc15: Peri<'static, PC15>,
    ) {
        let phy = UsbPdPhy::new_async(usbpd, pc14, pc15, Irq);
        while phy.detect_cc().is_err() {
            self.set_status(Status::Legacy5V);
            Timer::after_millis(200).await;
        }
        self.set_status(Status::Negotiating);

        // Restore comparator threshold to 0.66V (detect_cc leaves it at 0.22V).
        hal::pac::USBPD.port_cc1().modify(|w| w.set_cc_ce(PortCcCe::V0_66));
        hal::pac::USBPD.port_cc2().modify(|w| w.set_cc_ce(PortCcCe::V0_66));

        let driver = UsbpdSinkDriver { usbpd: phy };
        let mut sink: Sink<_, EmbassySinkTimer, _> = Sink::new(driver, Device(self));
        let _ = sink.run().await;

        // Non-PD port or unresponsive partner: settle on legacy 5 V once (replug reboots the MCU).
        {
            let mut s = self.state.0.borrow_mut();
            s.contract = None;
            s.inflight = None;
        }
        self.set_status(Status::Legacy5V);
        POWER.auto_off();
    }
}

fn parse_caps(src: &SourceCapabilities) -> Caps {
    let mut caps = Caps::default();
    for (i, pdo) in src.pdos().iter().enumerate() {
        if caps.len as usize >= caps.pdos.len() {
            break;
        }
        let pos = (i + 1) as u8;
        let parsed = match pdo {
            PowerDataObject::FixedSupply(fixed) => {
                let mv = fixed.voltage().get_mv() as u16;
                Some(Pdo {
                    pos,
                    pps: false,
                    lo: mv,
                    hi: mv,
                    ma: fixed.max_current().get_ma() as u16,
                })
            }
            PowerDataObject::Augmented(Augmented::Spr(pps)) => Some(Pdo {
                pos,
                pps: true,
                lo: pps.min_voltage().get_mv() as u16,
                hi: pps.max_voltage().get_mv() as u16,
                ma: pps.max_current().get_ma() as u16,
            }),
            _ => None,
        };
        if let Some(p) = parsed {
            caps.pdos[caps.len as usize] = p;
            caps.len += 1;
        }
    }
    caps
}

fn build_rdo(pdo: Pdo, mv: u16, ma: u16) -> request::PowerSource {
    if pdo.pps {
        let ma = ma.saturating_add(CARD_MA).min(pdo.ma);
        request::PowerSource::Pps(
            request::Pps(0)
                .with_raw_output_voltage(mv / 20)
                .with_raw_operating_current((ma / 50).min(0x7f))
                .with_object_position(pdo.pos)
                .with_no_usb_suspend(true)
                .with_usb_communications_capable(true),
        )
    } else {
        let raw_ma = (pdo.ma / 10).min(0x3ff);
        request::PowerSource::FixedVariableSupply(
            request::FixedVariableSupply(0)
                .with_raw_operating_current(raw_ma)
                .with_raw_max_operating_current(raw_ma)
                .with_object_position(pdo.pos)
                .with_no_usb_suspend(true)
                .with_usb_communications_capable(true),
        )
    }
}

fn build_request(want: Target, caps: &[Pdo], sticky: Option<u8>) -> Option<request::PowerSource> {
    let (pdo, mv, ma) = match want {
        Target::Safe5V => {
            let p = caps
                .iter()
                .copied()
                .find(|p| !p.pps && p.lo == power::MV_MIN)?;
            (p, p.lo, p.ma)
        }
        Target::Psu { mv, ma } => (select_pdo(caps, mv, sticky)?, mv, ma),
    };
    Some(build_rdo(pdo, mv, ma))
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

fn map_tx_err(e: UsbpdError) -> usbpd_traits::DriverTxError {
    match e {
        UsbpdError::HardReset => usbpd_traits::DriverTxError::HardReset,
        _ => usbpd_traits::DriverTxError::Discarded,
    }
}

impl SinkDriver for UsbpdSinkDriver<'_> {
    async fn wait_for_vbus(&mut self) {
        // The sink policy engine is only running when attached. Therefore VBus is present.
    }

    async fn receive(&mut self, buffer: &mut [u8]) -> Result<usize, usbpd_traits::DriverRxError> {
        match self.usbpd.receive(buffer).await {
            // usbpd panics on malformed/short frames in receive_message_type.
            Ok((Sop::Sop, size)) if size >= 2 => Ok(size),
            Err(UsbpdError::HardReset) => Err(usbpd_traits::DriverRxError::HardReset),
            Ok(_) | Err(_) => Err(usbpd_traits::DriverRxError::Discarded),
        }
    }

    async fn transmit(&mut self, data: &[u8]) -> Result<(), usbpd_traits::DriverTxError> {
        self.usbpd.transmit(data).await.map_err(map_tx_err)
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), usbpd_traits::DriverTxError> {
        self.usbpd.transmit_hardreset().await.map_err(map_tx_err)
    }
}

struct Device<'a>(&'a Usbpd);

impl DevicePolicyManager for Device<'_> {
    async fn request(&mut self, source_capabilities: &SourceCapabilities) -> request::PowerSource {
        // New capabilities may replace the live contract.
        POWER.auto_off();
        let caps = parse_caps(source_capabilities);

        let target = {
            let mut s = self.0.state.0.borrow_mut();
            s.contract = None;
            s.inflight = None;
            s.target
        };
        self.0.set_status(Status::Ready(caps));
        self.0.target_changed.clear();

        let (want, req) = if let Some(req) = build_request(target, &caps, None) {
            (target, req)
        } else if let Some(req) = build_request(Target::Safe5V, &caps, None) {
            (Target::Safe5V, req)
        } else {
            // vSafe5V is mandatory; fall back safely if a source is out of spec.
            self.0.set_status(Status::Legacy5V);
            core::future::pending().await
        };
        self.0.state.0.borrow_mut().inflight = Some(want);
        req
    }

    async fn get_event(&mut self, _source_capabilities: &SourceCapabilities) -> Event {
        self.0.target_changed.wait().await;
        let mut s = self.0.state.0.borrow_mut();
        let sticky = if POWER.is_enabled() {
            s.contract.map(|c| c.pos)
        } else {
            None
        };
        let target = s.target;
        match build_request(target, s.caps(), sticky) {
            Some(req) => {
                s.inflight = Some(target);
                Event::RequestPower(req)
            }
            None => Event::None,
        }
    }

    async fn transition_power(&mut self, accepted: &request::PowerSource) {
        let mut s = self.0.state.0.borrow_mut();
        s.contract = s.inflight.take().map(|target| Contract {
            pos: accepted.object_position(),
            target,
        });
    }

    async fn hard_reset(&mut self) {
        {
            let mut s = self.0.state.0.borrow_mut();
            s.contract = None;
            s.inflight = None;
        }
        POWER.auto_off();
    }
}
