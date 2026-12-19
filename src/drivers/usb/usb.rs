// Almost fully copied from rv003usb
// MIT License

// Copyright (c) 2023 CNLohr

// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:

// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.

// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
use ch32_hal::interrupt::InterruptExt;
use ch32_hal::pac;
use ch32_hal::pac::usb::vals::{EpRxResponse, EpTxResponse, UsbToken};
use ch32_hal::pac::{FLASH, PFIC, RCC};

use core::hint::unreachable_unchecked;

const ENDPOINT0_SIZE: usize = 8;

/// Handshake for reboot-to-bootloader
enum RebootHandshake {
    Idle,
    ReportSeen,
    MagicSeen,
}

/// Data toggle of the next packet. This only selects DATA0 vs DATA1
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum DataToggle {
    Data0,
    Data1,
}

impl DataToggle {
    fn flip(self) -> Self {
        match self {
            Self::Data0 => Self::Data1,
            Self::Data1 => Self::Data0,
        }
    }
}

struct UsbEndpoint {
    /// Bytes of the response already handed to the SIE.
    sent: usize,
    /// Data toggle of the next IN packet.
    toggle_in: DataToggle,
    /// Control-response payload staged out over successive IN tokens
    /// (None/empty → zero-length status packets).
    response: Option<&'static [u8]>,
    /// SRAM staging buffer (USBFS DMA cannot read flash).
    staging: *mut u8,
}
impl UsbEndpoint {
    const fn new(staging: *mut u8) -> Self {
        Self {
            sent: 0,
            toggle_in: DataToggle::Data0,
            response: None,
            staging,
        }
    }

    /// The next up-to-`max`-byte chunk of the response (empty slice = ZLP).
    fn next_chunk(&mut self, max: usize) -> &'static [u8] {
        let Some(resp) = self.response else {
            return &[];
        };
        let end = (self.sent + max).min(resp.len());
        let chunk = &resp[self.sent..end];
        self.sent = end;
        chunk
    }
}

#[repr(C, packed)]
struct SetupPacket {
    request_type: u8,
    request: u8,
    value: u16,
    index: u16,
    length: u16,
}

mod request {
    pub const GET_STATUS: u8 = 0x00;
    pub const SET_ADDRESS: u8 = 0x05;
    pub const GET_DESCRIPTOR: u8 = 0x06;
    pub const GET_CONFIGURATION: u8 = 0x08;
    pub const SET_CONFIGURATION: u8 = 0x09;
    pub const SET_INTERFACE: u8 = 0x0B;
    // HID class requests:
    pub const SET_REPORT: u8 = 0x09;
    pub const SET_IDLE: u8 = 0x0A;
    pub const SET_PROTOCOL: u8 = 0x0B;
    // CDC ACM class requests:
    pub const SET_LINE_CODING: u8 = 0x20;
    pub const GET_LINE_CODING: u8 = 0x21;
    pub const SET_CONTROL_LINE_STATE: u8 = 0x22;
}

mod request_type {
    /// Standard request, data phase host-to-device.
    pub const STANDARD_OUT: u8 = 0x00;
    /// Standard request, data phase device-to-host.
    pub const STANDARD_IN: u8 = 0x80;
    /// Class request, data phase host-to-device.
    pub const CLASS_OUT: u8 = 0x20;
    /// Class request, data phase device-to-host.
    pub const CLASS_IN: u8 = 0xA0;
}

pub(crate) struct UsbIf<const EPS: usize> {
    /// SET_ADDRESS: `DEV_AD` latches only once the status stage is ACKed.
    pending_address: Option<u8>,
    config_value: u8,
    reboot: RebootHandshake,
    usb_handle_user_in_request: fn(usize, DataToggle, &mut Self),
    usb_handle_user_out_request: fn(usize, &[u8], &mut Self),
    usb_handle_poll: fn(&mut Self),
    get_descriptor_info: fn(u16, u16) -> Option<&'static [u8]>,
    eps: [UsbEndpoint; EPS], // ENDPOINTS
}

impl<const EPS: usize> UsbIf<EPS> {
    pub(crate) fn new(
        usb_handle_user_in_request: fn(usize, DataToggle, &mut Self),
        usb_handle_user_out_request: fn(usize, &[u8], &mut Self),
        usb_handle_poll: fn(&mut Self),
        get_descriptor_info: fn(u16, u16) -> Option<&'static [u8]>,
    ) -> Self {
        Self {
            pending_address: None,
            config_value: 0,
            reboot: RebootHandshake::Idle,
            usb_handle_user_in_request,
            usb_handle_user_out_request,
            usb_handle_poll,
            get_descriptor_info,
            eps: core::array::from_fn(|ep| UsbEndpoint::new(ep_staging(ep))),
        }
    }

    /// Data toggle the next IN packet on `ep` must carry.
    pub(crate) fn usb_in_toggle(&self, ep: usize) -> DataToggle {
        self.eps[ep].toggle_in
    }

    /// Whether an IN packet is still armed on `ep`
    pub(crate) fn usb_in_armed(&self, ep: usize) -> bool {
        regs().uep01234_ctrl(ep).read().t_res() == EpTxResponse::ACK
    }

    pub(crate) fn usb_send_empty(&mut self, ep: usize, token: DataToggle) {
        self.usb_send_data(ep, &[], token);
    }

    #[inline(never)]
    pub(crate) fn usb_send_data(&mut self, ep: usize, data: &[u8], token: DataToggle) {
        let dst = self.eps[ep].staging;
        debug_assert!(data.len() <= 64);
        unsafe { core::ptr::copy_nonoverlapping(data.as_ptr(), dst, data.len()) };
        let r = regs();
        r.uep01234_t_len(ep)
            .write(|v| v.set_t_len(data.len() as u8));
        r.uep01234_ctrl(ep).modify(|v| {
            v.set_t_tog(token == DataToggle::Data1);
            v.set_t_res(EpTxResponse::ACK);
        });
    }

    pub(crate) fn usb_interrupt_handler(&mut self) {
        let r = regs();
        let fg = r.int_fg().read();

        if fg.transfer() {
            let st = r.int_st().read();
            match st.mask_token() {
                UsbToken::SETUP if st.setup_act() => self.handle_setup(),
                UsbToken::IN => self.handle_in(st.mask_uis_endp() as usize),
                UsbToken::OUT => self.handle_out(st.mask_uis_endp() as usize, st.tog_ok()),
                _ => {} // SOF, spurious SETUP edges
            }
            // Clear only after the event is handled
            r.int_fg().write(|w| w.set_transfer(true));
        } else if fg.bus_rst() {
            r.int_fg().write(|w| w.set_bus_rst(true)); // w1c
            self.bus_reset();
        } else if fg.fifo_ov() {
            r.int_fg().write(|w| w.set_fifo_ov(true));
        } else if fg.suspend() {
            r.int_fg().write(|w| w.set_suspend(true));
        }

        (self.usb_handle_poll)(self);
    }

    fn bus_reset(&mut self) {
        let r = regs();
        self.pending_address = None;
        self.config_value = 0;
        self.reboot = RebootHandshake::Idle;
        r.dev_ad().write(|v| v.set_mask_usb_addr(0));
        for e in &mut self.eps {
            e.sent = 0;
            e.toggle_in = DataToggle::Data0;
            e.response = None;
        }
        for ep in 0..self.eps.len() {
            reset_ep_ctrl(r, ep);
        }

        let cb = self.usb_handle_user_in_request;
        for ep in 1..self.eps.len() {
            cb(ep, self.eps[ep].toggle_in, self);
        }
    }

    fn handle_setup(&mut self) {
        let r = regs();
        let mut stall = false;
        let mut wait_out = false;

        {
            let e = &mut self.eps[0];
            e.toggle_in = DataToggle::Data1; // responses start at DATA1
            e.sent = 0;
            e.response = None;

            // The next OUT on EP0 (data stage or status ZLP) always carries
            // DATA1, and a fresh SETUP accepts it again — clearing any STALL
            // a previous unsupported request left on the OUT side.
            r.uep01234_ctrl(0).modify(|v| {
                v.set_r_tog(true);
                v.set_r_res(EpRxResponse::ACK);
            });

            // Snapshot the request by value (SetupPacket is packed, align 1) —
            // the next SETUP could overwrite the buffer.
            let p = unsafe { (e.staging as *const SetupPacket).read() };
            self.reboot = RebootHandshake::Idle;

            match (p.request_type & 0xE0, p.request) {
                (request_type::STANDARD_OUT, request::SET_ADDRESS) => {
                    self.pending_address = Some(p.value as u8);
                }
                (request_type::STANDARD_OUT, request::SET_CONFIGURATION) => {
                    self.config_value = p.value as u8;
                }
                (request_type::STANDARD_OUT, request::SET_INTERFACE) => {
                    // No alternate settings: the status ZLP completes it.
                }
                (request_type::STANDARD_IN, request::GET_STATUS) => {
                    // Bus-powered, no remote wakeup: two zero bytes.
                    let len = (p.length as usize).min(2);
                    e.response = Some(&GET_STATUS_RESP[..len]);
                }
                (request_type::STANDARD_IN, request::GET_CONFIGURATION) => {
                    // SAFETY: single-byte staging cell only touched in the ISR.
                    unsafe { GET_CONFIG_RESP[0] = self.config_value };
                    let len = (p.length as usize).min(1);
                    let resp: &'static [u8; 1] = unsafe { &*(&raw const GET_CONFIG_RESP) };
                    e.response = Some(&resp[..len]);
                }
                (request_type::STANDARD_IN, request::GET_DESCRIPTOR) => {
                    match (self.get_descriptor_info)(p.value, p.index) {
                        Some(desc) => {
                            let len = (p.length as usize).min(desc.len());
                            e.response = Some(&desc[..len]);
                        }
                        None => {
                            // Unknown descriptor type (device qualifier, ...):
                            // STALL rather than answering an empty data stage.
                            stall = true;
                        }
                    }
                }
                (request_type::CLASS_OUT, request::SET_REPORT) => {
                    // hid_send_feature_report: the payload follows as an OUT
                    // packet on EP0, so arm the status ZLP in `handle_out`.
                    wait_out = p.length > 0;
                    if p.value == 0x03fd
                        && p.index == 2
                        && p.length as usize == BOOTLOADER_MAGIC.len()
                    {
                        self.reboot = RebootHandshake::ReportSeen;
                    }
                }
                (request_type::CLASS_OUT, request::SET_IDLE | request::SET_PROTOCOL) => {
                    // Boot keyboard: accepted, no state kept.
                }
                (
                    request_type::CLASS_OUT,
                    request::SET_LINE_CODING | request::SET_CONTROL_LINE_STATE,
                ) => {
                    // CDC ACM: accepted, no state kept.
                    wait_out = p.length > 0;
                }
                (request_type::CLASS_IN, request::GET_LINE_CODING) => {
                    let len = (p.length as usize).min(LINE_CODING.len());
                    e.response = Some(&LINE_CODING[..len]);
                }
                _ => stall = true,
            }
        }

        // Arm the response now: the SIE NAKs IN tokens while nothing is armed.
        // (SET_REPORT payloads arm the status stage in `handle_out`.)
        if stall {
            // Unsupported request: STALL both directions until the next SETUP.
            r.uep01234_ctrl(0).write(|v| {
                v.set_t_tog(true);
                v.set_t_res(EpTxResponse::STALL);
                v.set_r_tog(true);
                v.set_r_res(EpRxResponse::STALL);
            });
        } else if !wait_out {
            let toggle = self.eps[0].toggle_in;
            let chunk = self.eps[0].next_chunk(ENDPOINT0_SIZE);
            self.usb_send_data(0, chunk, toggle);
        }
    }

    fn handle_in(&mut self, endp: usize) {
        if endp >= self.eps.len() {
            return; // stale INT_ST can report an endpoint we don't have
        }
        let r = regs();

        let e = &mut self.eps[endp];
        e.toggle_in = e.toggle_in.flip();
        let sendtok = e.toggle_in;
        r.uep01234_ctrl(endp)
            .modify(|v| v.set_t_res(EpTxResponse::NAK));

        if matches!(self.reboot, RebootHandshake::MagicSeen) {
            // The status ZLP of the reboot request was ACKed.

            // TODO verify this works on x035 (and probably replace it with another mechanism)
            // Initiate boot into bootloader
            FLASH.boot_modekeyp().write(|w| w.set_modekeyr(0x45670123)); // FLASH_KEY1
            FLASH.boot_modekeyp().write(|w| w.set_modekeyr(0xCDEF89AB)); // FLASH_KEY2
            FLASH.statr().write(|w| w.set_boot_mode(true)); // 1<<14: boot bootloader code after reset.

            RCC.rstsckr().write(|w| w.set_rmvf(true));
            // reset here
            PFIC.sctlr().write(|w| w.set_sysreset(true));
            unsafe { unreachable_unchecked() };
        } else if endp != 0 {
            (self.usb_handle_user_in_request)(endp, sendtok, self);
        } else {
            if let Some(addr) = self.pending_address.take() {
                // The status stage of SET_ADDRESS was ACKed: switch addresses.
                r.dev_ad().write(|v| v.set_mask_usb_addr(addr));
            }
            // Stage the next chunk of the control response (or a ZLP).
            let chunk = self.eps[endp].next_chunk(ENDPOINT0_SIZE);
            self.usb_send_data(endp, chunk, sendtok);
        }
    }

    fn handle_out(&mut self, endp: usize, tog_ok: bool) {
        if endp >= self.eps.len() {
            return;
        }
        // UIS_TOG_OK is only checked on EP0 (as in the EVT/ch32fun/ch32-hal):
        // off EP0 this SIE reports it unreliably, and dropping a valid OUT
        // there would desync the data toggle (the host still ACKs it).
        if endp == 0 && !tog_ok {
            return;
        }
        let r = regs();

        r.uep01234_ctrl(endp).modify(|v| v.set_r_tog(!v.r_tog()));

        let data = self.eps[endp].staging;
        let len = (r.rx_len().read().0 as usize).min(64);
        if endp == 0 {
            if matches!(self.reboot, RebootHandshake::ReportSeen) {
                // SAFETY: the SIE just wrote `len` (<= 64) bytes into EP0's staging buffer.
                let payload = unsafe { core::slice::from_raw_parts(data as *const u8, len) };
                self.reboot = if payload == BOOTLOADER_MAGIC {
                    RebootHandshake::MagicSeen
                } else {
                    RebootHandshake::Idle
                };
            } else {
                self.reboot = RebootHandshake::Idle;
            }
            // The control write is done: answer its status stage with a ZLP.
            self.usb_send_empty(0, self.eps[0].toggle_in);
        } else {
            // SAFETY: the SIE just wrote `len` (≤ 64) bytes into this
            // endpoint's 64-byte staging buffer.
            let data = unsafe { core::slice::from_raw_parts(data as *const u8, len) };
            (self.usb_handle_user_out_request)(endp, data, self);
        }
    }
}

fn regs() -> pac::usb::Usbd {
    unsafe { pac::usb::Usbd::from_ptr(pac::USBFS.as_ptr()) }
}

/// One staging buffer per endpoint (as USBFS can't stream from Flash).
/// EP0's buffer is shared by both directions at UEP0_DMA + 0.
#[repr(C, align(4))]
struct EpBuffer([u8; 64]);

/// Index: 0 = EP0, 1 = EP4, 2 = EP1, 3 = EP2, 4 = EP3. EP4 has no DMA
/// register of its own and sits at UEP0_DMA+64 (RM Table 18-2), directly
/// behind EP0's buffer.
const NUM_STAGING_BUFS: usize = 5;

static mut EP_BUFS: [EpBuffer; NUM_STAGING_BUFS] = [
    EpBuffer([0; 64]),
    EpBuffer([0; 64]),
    EpBuffer([0; 64]),
    EpBuffer([0; 64]),
    EpBuffer([0; 64]),
];

fn ep_buf_index(ep: usize) -> usize {
    match ep {
        0 => 0,
        4 => 1,
        e => e + 1,
    }
}

/// GET_STATUS response: bus-powered, no remote wakeup.
static GET_STATUS_RESP: [u8; 2] = [0x00, 0x00];

/// GET_CONFIGURATION response: filled in from `UsbIf::config_value`.
static mut GET_CONFIG_RESP: [u8; 1] = [0x00];

/// GET_LINE_CODING response: 115200 baud, 8N1.
static LINE_CODING: [u8; 7] = [0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08];

/// Feature-report payload that arms the built-in bootloader.
const BOOTLOADER_MAGIC: [u8; 7] = [0xfd, 0x12, 0x34, 0xaa, 0xbb, 0xcc, 0xdd];

fn ep_staging(ep: usize) -> *mut u8 {
    debug_assert!(ep < 5, "no staging buffer for this endpoint");
    unsafe { (&raw mut EP_BUFS[ep_buf_index(ep)]) as *mut u8 }
}

/// EP0 (SETUP/data) and EP2 (CDC bulk OUT) accept OUT packets; the rest NAK.
fn reset_ep_ctrl(r: pac::usb::Usbd, ep: usize) {
    r.uep01234_ctrl(ep).write(|v| {
        v.set_r_tog(false);
        v.set_r_res(if ep == 0 || ep == 2 {
            EpRxResponse::ACK
        } else {
            EpRxResponse::NAK
        });
        v.set_t_tog(false);
        v.set_t_res(EpTxResponse::NAK);
    });
}

/// Bring the USBFS up in device mode (mirrors ch32-hal)
pub fn usbfs_init() {
    let r = regs();

    // Reset the SIE, wait ≥ 10 µs per the RM
    r.ctrl().write(|w| {
        w.set_clr_all(true);
        w.set_reset_sie(true);
    });
    for _ in 0..2000 {
        core::hint::spin_loop();
    }
    r.ctrl().write(|_| {});

    r.int_en().write(|w| {
        w.set_suspend(true);
        w.set_transfer(true);
        w.set_bus_rst(true);
    });
    r.ctrl().write(|w| {
        w.set_int_busy(true);
        w.set_dma_en(true);
        w.set_sys_ctrl(0b10); // Enable D+ pull-up
    });

    // SAFETY: read-only address computation on the staging buffers.
    for ep in 0..4 {
        let addr = unsafe { (&raw const EP_BUFS[ep_buf_index(ep)]) as usize };
        r.uep0123_dma(ep).write(|v| v.set_buf_addr(addr as u16));
    }

    r.uep4_1_mod().modify(|v| {
        v.set_tx_en(1, true); // EP1 IN (keyboard)
        v.set_tx_en(0, true); // EP4 IN (CDC notification)
    });
    r.uep2_3_mod().modify(|v| {
        v.set_rx_en(0, true); // EP2 OUT (CDC bulk)
        v.set_tx_en(1, true); // EP3 IN (CDC bulk)
    });

    // EP0 answers SETUP, EP2 accepts bulk OUT; the rest NAK until armed
    // (EP1 is re-armed by the first bus reset).
    for ep in 0..5 {
        reset_ep_ctrl(r, ep);
    }

    // Clear flags latched while the pull-up was already up.
    r.int_fg().write(|w| {
        w.set_bus_rst(true);
        w.set_transfer(true);
        w.set_suspend(true);
        w.set_fifo_ov(true);
    });

    ch32_hal::interrupt::USBFS.set_priority(ch32_hal::interrupt::Priority::P8);
    unsafe {
        ch32_hal::interrupt::USBFS.unpend();
        ch32_hal::interrupt::USBFS.enable();
    }

    // Enable the physical port only after the IRQ is live.
    r.udev_ctrl().write(|w| {
        w.set_pd_dis(true);
        w.set_port_en(true);
    });
}
