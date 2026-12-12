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

const ENDPOINT0_SIZE: u32 = 8;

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
    pub const SET_CONFIGURATION: u8 = 0x09;
    pub const SET_INTERFACE: u8 = 0x0B;
    // HID class requests:
    pub const SET_REPORT: u8 = 0x09;
    pub const SET_IDLE: u8 = 0x0A;
    pub const SET_PROTOCOL: u8 = 0x0B;
}

mod request_type {
    /// Standard request, data phase host-to-device.
    pub const STANDARD_OUT: u8 = 0x00;
    /// Standard request, data phase device-to-host.
    pub const STANDARD_IN: u8 = 0x80;
    /// Class request, data phase host-to-device.
    pub const CLASS_OUT: u8 = 0x20;
}

pub(crate) struct UsbIf<const EPS: usize> {
    /// SET_ADDRESS: `DEV_AD` latches only once the status stage is ACKed.
    pending_address: Option<u8>,
    reboot: RebootHandshake,
    usb_handle_user_in_request: fn(usize, DataToggle, &mut Self),
    get_descriptor_info: fn(u16, u16) -> Option<&'static [u8]>,
    eps: [UsbEndpoint; EPS], // ENDPOINTS
}

impl<const EPS: usize> UsbIf<EPS> {
    pub(crate) fn new(
        usb_handle_user_in_request: fn(usize, DataToggle, &mut Self),
        get_descriptor_info: fn(u16, u16) -> Option<&'static [u8]>,
    ) -> Self {
        Self {
            pending_address: None,
            reboot: RebootHandshake::Idle,
            usb_handle_user_in_request,
            get_descriptor_info,
            eps: core::array::from_fn(|ep| UsbEndpoint::new(ep_staging(ep))),
        }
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

        if fg.bus_rst() {
            r.int_fg().write(|w| w.set_bus_rst(true)); // w1c
            self.bus_reset();
        }
        if fg.fifo_ov() {
            r.int_fg().write(|w| w.set_fifo_ov(true));
        }
        if fg.suspend() {
            r.int_fg().write(|w| w.set_suspend(true));
        }
        if fg.transfer() {
            let st = r.int_st().read();
            // Clear first: while UIF_TRANSFER is set the SIE NAKs everything (INT_BUSY).
            r.int_fg().write(|w| w.set_transfer(true));
            match st.mask_token() {
                UsbToken::SETUP if st.setup_act() => self.handle_setup(0),
                UsbToken::IN => self.handle_in(st.mask_uis_endp() as u32),
                UsbToken::OUT if st.tog_ok() => {
                    self.handle_out(st.mask_uis_endp() as u32);
                }
                _ => {} // SOF, spurious SETUP edges, dropped toggles
            }
        }
    }

    fn bus_reset(&mut self) {
        let r = regs();
        self.pending_address = None;
        self.reboot = RebootHandshake::Idle;
        r.dev_ad().write(|v| v.set_mask_usb_addr(0));
        for e in &mut self.eps {
            e.sent = 0;
            e.toggle_in = DataToggle::Data0;
            e.response = None;
        }
        r.uep01234_ctrl(0).write(|v| {
            v.set_r_tog(false);
            v.set_r_res(EpRxResponse::ACK);
            v.set_t_tog(false);
            v.set_t_res(EpTxResponse::NAK);
        });

        let cb = self.usb_handle_user_in_request;
        for ep in 1..self.eps.len() {
            cb(ep, self.eps[ep].toggle_in, self);
        }
    }

    fn handle_setup(&mut self, endp: u32) {
        let r = regs();
        let mut stall = false;

        {
            let e = &mut self.eps[endp as usize];
            e.toggle_in = DataToggle::Data1; // responses start at DATA1
            e.sent = 0;
            e.response = None;

            // The next OUT on EP0 (data stage or status ZLP) always carries DATA1
            r.uep01234_ctrl(endp as usize).modify(|v| v.set_r_tog(true));

            // Snapshot the request by value (SetupPacket is packed, align 1) —
            // the next SETUP could overwrite the buffer.
            let p = unsafe { (e.staging as *const SetupPacket).read() };

            match (p.request_type & 0xE0, p.request) {
                (request_type::STANDARD_OUT, request::SET_ADDRESS) => {
                    self.pending_address = Some(p.value as u8);
                }
                (
                    request_type::STANDARD_OUT,
                    request::SET_CONFIGURATION | request::SET_INTERFACE,
                ) => {
                    // Nothing to do: the status ZLP below completes it.
                }
                (request_type::STANDARD_IN, request::GET_STATUS) => {
                    // Bus-powered, no remote wakeup: two zero bytes.
                    let len = (p.length as usize).min(2);
                    e.response = Some(&GET_STATUS_RESP[..len]);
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
                    // packet on EP0, so no response is armed yet.
                    if p.value == 0x03fd && p.index == 0 {
                        self.reboot = RebootHandshake::ReportSeen;
                    }
                }
                (request_type::CLASS_OUT, request::SET_IDLE | request::SET_PROTOCOL) => {
                    // Boot keyboard: accepted, no state kept.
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
        } else {
            let toggle = self.eps[endp as usize].toggle_in;
            let chunk = self.eps[endp as usize].next_chunk(ENDPOINT0_SIZE as usize);
            self.usb_send_data(endp as usize, chunk, toggle);
        }
    }

    fn handle_in(&mut self, endp: u32) {
        if endp as usize >= self.eps.len() {
            return; // stale INT_ST can report an endpoint we don't have
        }
        let r = regs();

        let e = &mut self.eps[endp as usize];
        e.toggle_in = e.toggle_in.flip();
        let sendtok = e.toggle_in;
        r.uep01234_ctrl(endp as usize)
            .modify(|v| v.set_t_res(EpTxResponse::NAK));

        if matches!(self.reboot, RebootHandshake::MagicSeen) {
            // The status ZLP of the reboot request was ACKed.

            // TODO verify this works on x035 (and probably replace it with another mechanism)
            // Initiate boot into bootloader
            FLASH.boot_modekeyp().write(|w| w.set_modekeyr(0x45670123)); // FLASH_KEY1
            FLASH.boot_modekeyp().write(|w| w.set_modekeyr(0xCDEF89AB)); // FLASH_KEY2
            FLASH.statr().write(|w| w.set_boot_mode(true)); // 1<<14 is zero, so, boot bootloader code. Unset for user code.

            FLASH.ctlr().write(|w| w.set_lock(true));
            RCC.rstsckr().write(|w| w.set_rmvf(true));
            // reset here
            PFIC.sctlr().write(|w| w.set_sysreset(true));
            unsafe { unreachable_unchecked() };
        } else if endp != 0 {
            (self.usb_handle_user_in_request)(endp as usize, sendtok, self);
        } else {
            if let Some(addr) = self.pending_address.take() {
                // The status stage of SET_ADDRESS was ACKed: switch addresses.
                r.dev_ad().write(|v| v.set_mask_usb_addr(addr));
            }
            // Stage the next chunk of the control response (or a ZLP).
            let chunk = self.eps[endp as usize].next_chunk(ENDPOINT0_SIZE as usize);
            self.usb_send_data(endp as usize, chunk, sendtok);
        }
    }

    fn handle_out(&mut self, endp: u32) {
        if endp as usize >= self.eps.len() {
            return;
        }
        let r = regs();

        r.uep01234_ctrl(endp as usize)
            .modify(|v| v.set_r_tog(!v.r_tog()));

        let data = self.eps[endp as usize].staging;
        if !matches!(self.reboot, RebootHandshake::Idle) {
            // SAFETY: the staging buffer is 64 bytes so it's always in-bounds
            let payload = unsafe { core::slice::from_raw_parts(data, BOOTLOADER_MAGIC.len()) };
            if endp == 0 && payload == BOOTLOADER_MAGIC {
                self.reboot = RebootHandshake::MagicSeen;
            } else {
                self.reboot = RebootHandshake::Idle;
            }
        }
        if endp == 0 {
            // The control write is done: answer its status stage with a ZLP.
            self.usb_send_empty(0, self.eps[0].toggle_in);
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

const NUM_STAGING_BUFS: usize = 2; // EP0 control, EP1 keyboard IN

static mut EP_BUFS: [EpBuffer; NUM_STAGING_BUFS] = [EpBuffer([0; 64]), EpBuffer([0; 64])];

/// GET_STATUS response: bus-powered, no remote wakeup.
static GET_STATUS_RESP: [u8; 2] = [0x00, 0x00];

/// Feature-report payload that arms the built-in bootloader.
const BOOTLOADER_MAGIC: [u8; 7] = [0xfd, 0x12, 0x34, 0xaa, 0xbb, 0xcc, 0xdd];

fn ep_staging(ep: usize) -> *mut u8 {
    debug_assert!(ep < NUM_STAGING_BUFS, "no staging buffer for this endpoint");
    unsafe { (&raw mut EP_BUFS[ep]) as *mut u8 }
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
    let ep0 = unsafe { (&raw const EP_BUFS[0]) as usize };
    let ep1 = unsafe { (&raw const EP_BUFS[1]) as usize };
    r.uep0123_dma(0).write(|v| v.set_buf_addr(ep0 as u16));
    r.uep0123_dma(1).write(|v| v.set_buf_addr(ep1 as u16));

    r.uep4_1_mod().modify(|v| v.set_tx_en(1, true)); // EP1 IN (keyboard)

    // EP0 answers SETUP; EP1 NAKs until the first bus reset re-arms it.
    r.uep01234_ctrl(0).write(|v| {
        v.set_r_tog(false);
        v.set_r_res(EpRxResponse::ACK);
        v.set_t_tog(false);
        v.set_t_res(EpTxResponse::NAK);
    });
    r.uep01234_ctrl(1).write(|v| {
        v.set_r_tog(false);
        v.set_r_res(EpRxResponse::NAK);
        v.set_t_tog(false);
        v.set_t_res(EpTxResponse::NAK);
    });

    // Clear flags latched while the pull-up was already up.
    r.int_fg().write(|w| {
        w.set_bus_rst(true);
        w.set_transfer(true);
        w.set_suspend(true);
        w.set_fifo_ov(true);
    });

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
