use crate::drivers::power::{self, POWER};
use crate::util::itoa::utoa10;
use crate::util::sync::Event as SyncEvent;
use ch32_hal as hal;
use ch32_hal::Peri;
use ch32_hal::interrupt::InterruptExt;
use ch32_hal::pac::usbpd::vals::{BmcAux, CcSel, PortCcCe};
use ch32_hal::peripherals::{PC14, PC15};
use ch32_hal::usbpd::UsbPdPhy;
use core::cell::RefCell;
use core::future::poll_fn;
use core::ops::Deref;
use core::task::Poll;
use embassy_time::{Duration, Timer};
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
        let phy = UsbPdPhy::new_blocking(usbpd, pc14, pc15);
        while phy.detect_cc().is_err() {
            self.set_status(Status::Legacy5V);
            Timer::after_millis(200).await;
        }
        // Don't perform the drop actions the HAL likes to perform
        core::mem::forget(phy);
        self.set_status(Status::Negotiating);

        // Restore comparator threshold to 0.66V (detect_cc leaves it at 0.22V).
        let r = hal::pac::USBPD;
        r.port_cc1().modify(|w| w.set_cc_ce(PortCcCe::V0_66));
        r.port_cc2().modify(|w| w.set_cc_ce(PortCcCe::V0_66));

        phy_init_isr();

        let driver = UsbpdSinkDriver {
            pd: self,
            skip_good_crc: None,
            awaiting_gc: None,
            pending_rx: None,
        };
        let mut sink: Sink<_, EmbassySinkTimer, _> = Sink::new(driver, Device(self));
        let _ = sink.run().await;

        phy_deinit_isr();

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

struct EmbassySinkTimer;

impl SinkTimer for EmbassySinkTimer {
    async fn after_millis(milliseconds: u64) {
        // CRCReceive is 1 ms; at 10 kHz (100 us/tick), after_millis(1) can fire at 901 us,
        // shorter than USB-PD tReceive max (1.1 ms). Clamp 1 ms to 1.3 ms so valid GoodCRCs aren't missed.
        let d = if milliseconds == 1 {
            Duration::from_micros(1300)
        } else {
            Duration::from_millis(milliseconds)
        };
        Timer::after(d).await
    }
}

const PD_MAX_FRAME: usize = 30;
const RX_RING_LEN: usize = 4;
const _: () = assert!(RX_RING_LEN.is_power_of_two());
const TX_SOP0: u8 = 0;
const TX_HARD_RESET: u8 = 0b10_10_10_01;

/// Control message GoodCRC: 2-byte header, zero data objects (`bits 14:12 == 0`), type `0x01`.
fn is_good_crc(data: &[u8]) -> bool {
    data.len() == 2 && (data[0] & 0x1f) == 1 && (data[1] & 0xf0) == 0
}

const fn good_crc_hdr(b0: u8, b1: u8) -> [u8; 2] {
    [(b0 & 0xc0) | 0x01, b1 & 0x0e]
}

#[repr(align(4))]
struct AlignedDmaBuf([u8; 32]);

static mut DMA_BUF: AlignedDmaBuf = AlignedDmaBuf([0; 32]);

#[derive(Clone, Copy, PartialEq, Eq)]
enum TxActive {
    Idle,
    GoodCrc,
    UserTx,
    Cancel,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum TxResult {
    Pending,
    Ok,
    HardReset,
    Err,
}

#[derive(Clone, Copy)]
struct RxSlot {
    len: u8,
    gc_sent: bool,
    data: [u8; PD_MAX_FRAME],
}

impl RxSlot {
    const EMPTY: Self = Self {
        len: 0,
        gc_sent: false,
        data: [0; PD_MAX_FRAME],
    };
}

enum RxOutcome {
    Slot(RxSlot),
    HardReset,
    Err,
}

struct PhyState {
    tx_active: TxActive,
    tx_result: TxResult,
    rx_ring: [RxSlot; RX_RING_LEN],
    rx_head: u8,
    rx_tail: u8,
    rx_count: u8,
    hard_reset_rx: bool,
    rx_err: bool,
    rx_clk: u16,
    tx_clk: u16,
    just_sent_gc: bool,
}

impl PhyState {
    const EMPTY: Self = Self {
        tx_active: TxActive::Idle,
        tx_result: TxResult::Pending,
        rx_ring: [RxSlot::EMPTY; RX_RING_LEN],
        rx_head: 0,
        rx_tail: 0,
        rx_count: 0,
        hard_reset_rx: false,
        rx_err: false,
        rx_clk: 0,
        tx_clk: 0,
        just_sent_gc: false,
    };
}

static mut PHY: PhyState = PhyState::EMPTY;

#[inline(always)]
fn delay_us_at_least(us: u32) {
    let mut iters = (hal::rcc::clocks().hclk.0 / 2_000_000).saturating_mul(us);
    if iters == 0 {
        iters = 1;
    }
    unsafe {
        core::arch::asm!(
            "2:",
            "addi {cnt}, {cnt}, -1",
            "bnez {cnt}, 2b",
            cnt = inout(reg) iters => _,
            options(nostack),
        );
    }
}

#[inline(always)]
fn clear_cc_lve() {
    let r = hal::pac::USBPD;
    r.port_cc1().modify(|w| w.set_cc_lve(false));
    r.port_cc2().modify(|w| w.set_cc_lve(false));
}

#[inline(always)]
fn clear_status_all() {
    hal::pac::USBPD.status().write(|w| {
        w.set_if_tx_end(true);
        w.set_if_rx_reset(true);
        w.set_if_rx_act(true);
        w.set_if_rx_byte(true);
        w.set_if_rx_bit(true);
        w.set_buf_err(true);
    });
}

#[inline(always)]
fn reset_bmc(ie_rx: bool, ie_tx: bool) {
    let r = hal::pac::USBPD;
    r.config().modify(|w| {
        w.set_ie_rx_act(ie_rx);
        w.set_ie_rx_reset(true);
        w.set_ie_tx_end(ie_tx);
        w.set_pd_all_clr(true);
    });
    r.config().modify(|w| w.set_pd_all_clr(false));
    clear_status_all();
}

fn arm_rx_isr(rx_clk: u16) {
    let r = hal::pac::USBPD;
    r.control().modify(|w| {
        w.set_bmc_start(false);
        w.set_pd_tx_en(false);
    });
    clear_cc_lve();
    reset_bmc(true, false);
    r.dma().write_value(unsafe { (&raw mut DMA_BUF.0) as u16 });
    r.bmc_clk_cnt().modify(|w| w.set_bmc_clk_cnt(rx_clk));
    r.control().modify(|w| w.set_bmc_start(true));
}

fn start_tx_isr(sop: u8, data: &[u8], tx_clk: u16) {
    let r = hal::pac::USBPD;
    r.control().modify(|w| w.set_bmc_start(false));
    reset_bmc(false, true);

    match r.config().read().cc_sel() {
        CcSel::CC1 => r.port_cc1().modify(|w| w.set_cc_lve(true)),
        _ => r.port_cc2().modify(|w| w.set_cc_lve(true)),
    }
    r.bmc_clk_cnt().write(|w| w.set_bmc_clk_cnt(tx_clk));
    if data.is_empty() {
        r.dma().write_value(0);
    } else {
        let n = data.len().min(PD_MAX_FRAME);
        unsafe {
            (&mut *(&raw mut DMA_BUF.0))[..n].copy_from_slice(&data[..n]);
        }
        r.dma().write_value(unsafe { (&raw mut DMA_BUF.0) as u16 });
    }
    r.tx_sel().write(|w| w.0 = sop);
    r.bmc_tx_sz().write(|w| w.set_bmc_tx_sz(data.len() as u16));
    r.control().modify(|w| w.set_pd_tx_en(true));
    r.control().modify(|w| w.set_bmc_start(true));
}

fn phy_init_isr() {
    let hclk_mhz = hal::rcc::clocks().hclk.0 / 1_000_000;
    let rx_clk = (hclk_mhz * 120 / 48 - 1) as u16;
    let tx_clk = (hclk_mhz * 80 / 48 - 1) as u16;
    critical_section::with(|_| unsafe {
        let p = &mut *(&raw mut PHY);
        *p = PhyState {
            rx_clk,
            tx_clk,
            ..PhyState::EMPTY
        };
        arm_rx_isr(rx_clk);
    });
    hal::interrupt::USBPD.set_priority(hal::interrupt::Priority::P1);
    unsafe {
        hal::interrupt::USBPD.unpend();
        hal::interrupt::USBPD.enable();
    }
}

fn phy_deinit_isr() {
    hal::interrupt::USBPD.disable();
    let r = hal::pac::USBPD;
    r.control().modify(|w| w.set_bmc_start(false));
    clear_cc_lve();
    r.config().modify(|w| {
        w.set_ie_rx_act(false);
        w.set_ie_rx_reset(false);
        w.set_ie_tx_end(false);
    });
}

#[qingke_rt::interrupt]
fn USBPD() {
    let r = hal::pac::USBPD;
    let st = r.status().read();
    let p = unsafe { &mut *(&raw mut PHY) };

    if st.if_rx_reset() {
        r.control().modify(|w| w.set_bmc_start(false));
        clear_cc_lve();
        r.status().write_value(st);
        p.hard_reset_rx = true;
        if p.tx_active == TxActive::UserTx {
            p.tx_result = TxResult::HardReset;
        }
        p.tx_active = TxActive::Idle;
        p.just_sent_gc = false;
        arm_rx_isr(p.rx_clk);
        return;
    }

    if st.buf_err() {
        r.control().modify(|w| w.set_bmc_start(false));
        clear_cc_lve();
        r.status().write_value(st);
        p.just_sent_gc = false;
        if p.tx_active == TxActive::UserTx {
            p.tx_result = TxResult::Err;
        } else {
            p.rx_err = true;
        }
        p.tx_active = TxActive::Idle;
        arm_rx_isr(p.rx_clk);
        return;
    }

    if st.if_tx_end() {
        r.control().modify(|w| w.set_bmc_start(false));
        clear_cc_lve();
        r.status().write_value(st);
        match p.tx_active {
            TxActive::GoodCrc => p.just_sent_gc = true,
            TxActive::UserTx => {
                p.just_sent_gc = false;
                p.tx_result = TxResult::Ok;
            }
            TxActive::Cancel | TxActive::Idle => p.just_sent_gc = false,
        }
        p.tx_active = TxActive::Idle;
        arm_rx_isr(p.rx_clk);
        return;
    }

    if st.if_rx_act() {
        r.control().modify(|w| w.set_bmc_start(false));
        let aux = st.bmc_aux();
        let byte_cnt = r.bmc_byte_cnt().read().bmc_byte_cnt() as usize;
        r.status().write_value(st);

        if p.tx_active == TxActive::Idle && aux == BmcAux::SOP0 && byte_cnt >= 6 {
            let n = (byte_cnt - 4).min(PD_MAX_FRAME);
            let mut slot = RxSlot::EMPTY;
            slot.len = n as u8;
            unsafe {
                slot.data[..n].copy_from_slice(&(&*(&raw const DMA_BUF.0))[..n]);
            }
            let send_gc = !is_good_crc(&slot.data[..n]);
            slot.gc_sent = send_gc;
            if (p.rx_count as usize) < RX_RING_LEN {
                p.rx_ring[p.rx_head as usize] = slot;
                p.rx_head = (p.rx_head + 1) & (RX_RING_LEN as u8 - 1);
                p.rx_count += 1;
            }
            if send_gc {
                let gc = good_crc_hdr(slot.data[0], slot.data[1]);
                // Respect USB-PD tInterFrameGap (>= 25 us) immediately inside ISR
                // so GoodCRC hits the wire in ~30 us regardless of block_on load.
                delay_us_at_least(26);
                p.tx_active = TxActive::GoodCrc;
                start_tx_isr(TX_SOP0, &gc, p.tx_clk);
            } else {
                arm_rx_isr(p.rx_clk);
            }
        } else {
            arm_rx_isr(p.rx_clk);
        }
        return;
    }

    // Clear any unexpected interrupt status bits defensively.
    r.status().write_value(st);
}

struct UsbpdSinkDriver<'d> {
    pd: &'d Usbpd,
    /// Header of the GoodCRC already transmitted by the ISR, so `usbpd`'s duplicate is skipped.
    skip_good_crc: Option<u16>,
    /// Expected GoodCRC header for the latest non-GoodCRC TX, used if Accept/Wait/Reject beats GoodCRC.
    awaiting_gc: Option<[u8; 2]>,
    /// Deferred RX frame queued when we synthesize an inferred GoodCRC ahead of Accept/Wait/Reject.
    pending_rx: Option<RxSlot>,
}

struct TxCancelGuard;
impl Drop for TxCancelGuard {
    fn drop(&mut self) {
        critical_section::with(|_| unsafe {
            let p = &mut *(&raw mut PHY);
            if p.tx_active == TxActive::UserTx {
                p.tx_active = TxActive::Cancel;
            }
            p.tx_result = TxResult::Pending;
        });
    }
}

impl UsbpdSinkDriver<'_> {
    fn finish_rx(&mut self, slot: &RxSlot, buffer: &mut [u8]) -> usize {
        let n = (slot.len as usize).min(buffer.len());
        buffer[..n].copy_from_slice(&slot.data[..n]);
        if slot.gc_sent {
            let gc = good_crc_hdr(slot.data[0], slot.data[1]);
            self.skip_good_crc = Some(u16::from_le_bytes(gc));
        }
        n
    }

    async fn send_raw(&self, sop: u8, data: &[u8]) -> Result<(), usbpd_traits::DriverTxError> {
        let gap_wait = critical_section::with(|_| unsafe { (&*(&raw const PHY)).just_sent_gc });
        if gap_wait {
            delay_us_at_least(26);
        }

        poll_fn(|_| {
            critical_section::with(|_| unsafe {
                let p = &mut *(&raw mut PHY);
                if p.hard_reset_rx {
                    return Poll::Ready(Err(usbpd_traits::DriverTxError::HardReset));
                }
                if p.tx_active != TxActive::Idle
                    || p.tx_result != TxResult::Pending
                    || hal::pac::USBPD.status().read().if_rx_act()
                {
                    return Poll::Pending;
                }
                p.just_sent_gc = false;
                p.tx_result = TxResult::Pending;
                p.tx_active = TxActive::UserTx;
                start_tx_isr(sop, data, p.tx_clk);
                Poll::Ready(Ok(()))
            })
        })
        .await?;

        let _guard = TxCancelGuard;
        poll_fn(|_| {
            critical_section::with(|_| unsafe {
                let p = &mut *(&raw mut PHY);
                let res = match p.tx_result {
                    TxResult::Pending => return Poll::Pending,
                    TxResult::Ok => Ok(()),
                    TxResult::HardReset => Err(usbpd_traits::DriverTxError::HardReset),
                    TxResult::Err => Err(usbpd_traits::DriverTxError::Discarded),
                };
                p.tx_result = TxResult::Pending;
                Poll::Ready(res)
            })
        })
        .await
    }
}

impl SinkDriver for UsbpdSinkDriver<'_> {
    async fn wait_for_vbus(&mut self) {
        // The sink policy engine is only running when attached. Therefore VBus is present.
    }

    async fn receive(&mut self, buffer: &mut [u8]) -> Result<usize, usbpd_traits::DriverRxError> {
        if let Some(slot) = self.pending_rx.take() {
            return Ok(self.finish_rx(&slot, buffer));
        }

        poll_fn(|_| {
            let outcome = critical_section::with(|_| unsafe {
                let p = &mut *(&raw mut PHY);
                if p.hard_reset_rx {
                    p.hard_reset_rx = false;
                    return Some(RxOutcome::HardReset);
                }
                if p.rx_count > 0 {
                    let slot = p.rx_ring[p.rx_tail as usize];
                    p.rx_tail = (p.rx_tail + 1) & (RX_RING_LEN as u8 - 1);
                    p.rx_count -= 1;
                    return Some(RxOutcome::Slot(slot));
                }
                if p.rx_err {
                    p.rx_err = false;
                    return Some(RxOutcome::Err);
                }
                None
            });

            match outcome {
                Some(RxOutcome::Slot(slot)) => {
                    let n = (slot.len as usize).min(buffer.len());
                    if let Some(exp_gc) = self.awaiting_gc.take() {
                        if is_good_crc(&slot.data[..n]) {
                            return Poll::Ready(Ok(self.finish_rx(&slot, buffer)));
                        }
                        // If Accept (3), Reject (4), or Wait (12) arrives without a preceding GoodCRC,
                        // the partner already received our message; satisfy wait_for_good_crc() first
                        // and deliver this response on the very next receive() call.
                        let is_reply =
                            (slot.data[1] & 0x70) == 0 && matches!(slot.data[0] & 0x1f, 3 | 4 | 12);
                        if is_reply {
                            self.pending_rx = Some(slot);
                            buffer[..2].copy_from_slice(&exp_gc);
                            return Poll::Ready(Ok(2));
                        }
                    }
                    Poll::Ready(Ok(self.finish_rx(&slot, buffer)))
                }
                Some(RxOutcome::HardReset) => {
                    self.awaiting_gc = None;
                    self.pending_rx = None;
                    Poll::Ready(Err(usbpd_traits::DriverRxError::HardReset))
                }
                Some(RxOutcome::Err) => Poll::Ready(Err(usbpd_traits::DriverRxError::Discarded)),
                None => Poll::Pending,
            }
        })
        .await
    }

    async fn transmit(&mut self, data: &[u8]) -> Result<(), usbpd_traits::DriverTxError> {
        if is_good_crc(data) {
            let hdr = u16::from_le_bytes([data[0], data[1]]);
            if self.skip_good_crc.take() == Some(hdr) {
                return Ok(());
            }
        } else {
            self.skip_good_crc = None;
        }
        self.awaiting_gc = None;
        self.pending_rx = None;
        let r = self.send_raw(TX_SOP0, data).await;
        if r.is_ok() && !is_good_crc(data) && data.len() >= 2 {
            self.awaiting_gc = Some(good_crc_hdr(data[0], data[1]));
        }
        r
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), usbpd_traits::DriverTxError> {
        self.awaiting_gc = None;
        self.pending_rx = None;
        // Avoid sending Hard Reset on non-PD / slow Type-C hosts before Source_Capabilities
        // is seen (otherwise the host drops VBUS and interrupts USB enumeration).
        if !matches!(self.pd.state.0.borrow().status, Status::Ready(_)) {
            return Ok(());
        }
        self.send_raw(TX_HARD_RESET, &[]).await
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
