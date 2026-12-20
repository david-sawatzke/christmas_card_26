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

        fn put(buf: &mut [u8], cur: &mut usize, s: &[u8]) -> Option<()> {
            let end = *cur + s.len();
            buf.get_mut(*cur..end)?.copy_from_slice(s);
            *cur = end;
            Some(())
        }
        fn put_milli(buf: &mut [u8], cur: &mut usize, val: u16) -> Option<()> {
            let mut tmp = [0u8; 10];
            put(buf, cur, utoa10((val / 1000) as u32, &mut tmp))?;
            let mut frac = val % 1000;
            if frac != 0 {
                put(buf, cur, b".")?;
                while frac != 0 {
                    put(buf, cur, &[b'0' + (frac / 100) as u8])?;
                    frac = (frac % 100) * 10;
                }
            }
            Some(())
        }

        let mut len = 0;
        for (i, p) in caps.iter().enumerate() {
            let mut cur = len;
            let ok = (|| {
                if i != 0 {
                    put(buf, &mut cur, b" ")?;
                }
                if p.pps {
                    put(buf, &mut cur, b"PPS:")?;
                    put_milli(buf, &mut cur, p.lo)?;
                    put(buf, &mut cur, b"-")?;
                    put_milli(buf, &mut cur, p.hi)?;
                } else {
                    put_milli(buf, &mut cur, p.lo)?;
                }
                put(buf, &mut cur, b"V/")?;
                put_milli(buf, &mut cur, p.ma)?;
                put(buf, &mut cur, b"A")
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
        hal::pac::USBPD
            .port_cc1()
            .modify(|w| w.set_cc_ce(PortCcCe::V0_66));
        hal::pac::USBPD
            .port_cc2()
            .modify(|w| w.set_cc_ce(PortCcCe::V0_66));

        let driver = UsbpdSinkDriver {
            usbpd: phy,
            pd: self,
            prearmed: false,
            skip_good_crc: None,
        };
        let mut sink: Sink<_, EmbassySinkTimer, _> = Sink::new(driver, Device(self));
        let _ = sink.run().await;

        // Non-PD port or unresponsive partner: settle on legacy 5 V once (replug reboots the MCU).
        {
            let mut s = self.state.0.borrow_mut();
            s.contract = None;
            s.inflight = None;
        }
        self.set_status(Status::Legacy5V);
        POWER.disable();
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

// USBPD DMA requires a 4-byte aligned buffer & stable address
#[repr(align(4))]
struct AlignedRxBuf([u8; 32]);

// Static so DMA target address stays valid regardless of future moves (single PD task, never from an ISR).
static mut PREARM_BUF: AlignedRxBuf = AlignedRxBuf([0; 32]);

struct UsbpdSinkDriver<'d> {
    usbpd: UsbPdPhy<'d, peripherals::USBPD, hal::mode::Async>,
    pd: &'d Usbpd,
    /// Set after a non-GoodCRC TX when `prearm_rx()` has already started RX for the peer's GoodCRC.
    prearmed: bool,
    /// Header of the GoodCRC we already transmitted in `receive()`, so `usbpd`'s duplicate is skipped.
    skip_good_crc: Option<u16>,
}

/// Control message GoodCRC: 2-byte header, zero data objects (`bits 14:12 == 0`), type `0x01`.
fn is_good_crc(data: &[u8]) -> bool {
    data.len() == 2 && (data[0] & 0x1f) == 1 && (data[1] & 0xf0) == 0
}

fn prearm_rx() {
    let r = hal::pac::USBPD;
    // Mirror ch32-hal's prepare_receive() immediately after TX completes so we don't
    // lose the GoodCRC preamble during usbpd's ~96 us TX->receive() turnaround.
    r.config().modify(|w| {
        // Poll-driven in finish_prearmed_rx(), so keep USBPD IRQs masked.
        w.set_ie_rx_act(false);
        w.set_ie_rx_reset(false);
        w.set_ie_tx_end(false);
        // Pulse PD_ALL_CLR to reset the BMC state machine and stale FIFO/status bits.
        w.set_pd_all_clr(true);
    });
    r.config().modify(|w| w.set_pd_all_clr(false));
    r.status().write(|w| {
        w.set_if_tx_end(true);
        w.set_if_rx_reset(true);
        w.set_if_rx_act(true);
        w.set_buf_err(true);
    });
    r.dma()
        .write_value(unsafe { (&raw mut PREARM_BUF.0) as u16 });
    r.control().modify(|w| w.set_pd_tx_en(false));
    // Mirrors ch32-hal's calc_bmc_clk_for_rx().
    let rx_clk = (hal::rcc::clocks().hclk.0 / 1_000_000 * 120 / 48 - 1) as u16;
    r.bmc_clk_cnt().modify(|w| w.set_bmc_clk_cnt(rx_clk));
    r.control().modify(|w| w.set_bmc_start(true));
}

fn finish_prearmed_rx(buf: &mut [u8]) -> Result<(Sop, usize), UsbpdError> {
    let r = hal::pac::USBPD;
    // GoodCRC arrives within ~550 us; cap wait at 1.5 ms so we never stall the executor.
    let deadline = embassy_time::Instant::now() + embassy_time::Duration::from_micros(1500);
    loop {
        let st = r.status().read();
        if st.buf_err() {
            r.control().modify(|w| w.set_bmc_start(false));
            r.status().write(|w| w.set_buf_err(true));
            return Err(UsbpdError::BufferError);
        }
        if st.if_rx_reset() {
            r.control().modify(|w| w.set_bmc_start(false));
            r.status().write(|w| w.set_if_rx_reset(true));
            return Err(UsbpdError::HardReset);
        }
        if st.if_rx_act() {
            r.control().modify(|w| w.set_bmc_start(false));
            // Drop trailing 4-byte CRC32; cap at USB-PD's 30-byte non-extended frame size.
            let n = (r.bmc_byte_cnt().read().bmc_byte_cnt() as usize)
                .saturating_sub(4)
                .min(buf.len())
                .min(30);
            unsafe {
                buf[..n].copy_from_slice(&(&*(&raw const PREARM_BUF.0))[..n]);
            }
            let aux = st.bmc_aux();
            r.status().write(|w| w.set_if_rx_act(true));
            return match aux {
                hal::pac::usbpd::vals::BmcAux::SOP0 => Ok((Sop::Sop, n)),
                hal::pac::usbpd::vals::BmcAux::SOP1 => Ok((Sop::SopPrime, n)),
                hal::pac::usbpd::vals::BmcAux::SOP2 => Ok((Sop::SopDoublePrime, n)),
                _ => Err(UsbpdError::Rejected),
            };
        }
        if embassy_time::Instant::now() >= deadline {
            r.control().modify(|w| w.set_bmc_start(false));
            return Err(UsbpdError::Timeout);
        }
    }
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
        let res = if self.prearmed {
            self.prearmed = false;
            finish_prearmed_rx(buffer)
        } else {
            self.usbpd.receive(buffer).await
        };
        match res {
            // usbpd panics on malformed/short frames in receive_message_type.
            Ok((Sop::Sop, size)) if size >= 2 => {
                // Send GoodCRC immediately instead of waiting ~340-500 us for usbpd's
                // protocol layer (which pushes past USB-PD's 195 us tGoodCRC / 0.9-1.1 ms tReceive).
                if !is_good_crc(&buffer[..size]) {
                    // Build GoodCRC header: preserve PD Spec Rev (bits 7:6), type = 0x01,
                    // mirror MessageID (bits 11:9), zero data objects and roles.
                    let gc = [(buffer[0] & 0xc0) | 0x01, buffer[1] & 0x0e];
                    // Respect USB-PD tInterFrameGap (>= 25 us) before replying.
                    hal::delay::Delay.delay_us(25);
                    if self.usbpd.transmit(&gc).await.is_ok() {
                        self.skip_good_crc = Some(u16::from_le_bytes(gc));
                    }
                }
                Ok(size)
            }
            Err(UsbpdError::HardReset) => Err(usbpd_traits::DriverRxError::HardReset),
            Ok(_) | Err(_) => Err(usbpd_traits::DriverRxError::Discarded),
        }
    }

    async fn transmit(&mut self, data: &[u8]) -> Result<(), usbpd_traits::DriverTxError> {
        self.prearmed = false;
        let expect_good_crc = if is_good_crc(data) {
            let hdr = u16::from_le_bytes([data[0], data[1]]);
            if self.skip_good_crc.take() == Some(hdr) {
                return Ok(());
            }
            false
        } else {
            self.skip_good_crc = None;
            true
        };
        let r = self.usbpd.transmit(data).await.map_err(map_tx_err);
        if r.is_ok() && expect_good_crc {
            prearm_rx();
            self.prearmed = true;
        }
        r
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), usbpd_traits::DriverTxError> {
        // Avoid sending Hard Reset on non-PD / slow Type-C hosts before Source_Capabilities
        // is seen (otherwise the host drops VBUS and interrupts USB enumeration).
        if !matches!(self.pd.state.0.borrow().status, Status::Ready(_)) {
            return Ok(());
        }
        self.usbpd.transmit_hardreset().await.map_err(map_tx_err)
    }
}

struct Device<'a>(&'a Usbpd);

impl DevicePolicyManager for Device<'_> {
    async fn request(&mut self, source_capabilities: &SourceCapabilities) -> request::PowerSource {
        // New capabilities may replace the live contract.
        POWER.disable();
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
        POWER.disable();
    }
}
