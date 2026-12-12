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

pub struct UsbEndpoint {
    count: u32,
    /// Next IN packet's data toggle; the SIE sends DATA1/0 per this flag.
    toggle_in: u16,
    max_len: u32,
    opaque: *const u8,
    /// SRAM staging buffer (USBFS DMA cannot read flash).
    staging: *mut u8,
}
impl UsbEndpoint {
    const fn new(staging: *mut u8) -> Self {
        Self {
            count: 0,
            toggle_in: 0,
            max_len: 0,
            opaque: core::ptr::null(),
            staging,
        }
    }
}

#[repr(C, packed)]
struct UsbUrb {
    w_request_type_lsb_request_msb: u16,
    l_value_lsb_index_msb: u32,
    w_length: u16,
}

pub struct UsbIf<const EPS: usize> {
    current_endpoint: u32,
    my_address: u32,
    reboot_armed: u32,
    /// SET_ADDRESS: `DEV_AD` latches only once the status stage is ACKed.
    address_armed: u32,
    usb_handle_user_in_request: fn(*mut UsbEndpoint, *mut u8, i32, u32, &mut Self),
    get_descriptor_info: fn(u32) -> (*const u8, u16),
    eps: [UsbEndpoint; EPS], // ENDPOINTS
}

impl<const EPS: usize> UsbIf<EPS> {
    pub fn new(
        usb_handle_user_in_request: fn(*mut UsbEndpoint, *mut u8, i32, u32, &mut Self),
        get_descriptor_info: fn(u32) -> (*const u8, u16),
    ) -> Self {
        Self {
            current_endpoint: 0,
            my_address: 0,
            reboot_armed: 0,
            address_armed: 0,
            usb_handle_user_in_request,
            get_descriptor_info,
            eps: core::array::from_fn(|ep| UsbEndpoint::new(ep_staging(ep))),
        }
    }

    pub fn usb_send_empty(&mut self, token: u32) {
        unsafe { self.usb_send_data(core::ptr::null(), 0, 0, token) };
    }

    #[inline(never)]
    pub unsafe fn usb_send_data(
        &mut self,
        data: *const u8,
        length: u32,
        poly_function: u32,
        token: u32,
    ) {
        let ep = self.current_endpoint as usize;
        let dst = self.eps[ep].staging;
        let _ = poly_function; // TODO remove
        unsafe {
            for i in 0..length as usize {
                dst.add(i).write_volatile(data.add(i).read_volatile());
            }
        }
        let r = regs();
        r.uep01234_t_len(ep).write(|v| v.set_t_len(length as u8));
        r.uep01234_ctrl(ep).modify(|v| {
            v.set_t_tog(token & 0x08 != 0);
            v.set_t_res(EpTxResponse::ACK);
        });
    }

    pub unsafe extern "C" fn usb_interrupt_handler(&mut self) {
        let r = regs();
        let fg = r.int_fg().read();

        if fg.bus_rst() {
            r.int_fg().write(|w| w.set_bus_rst(true)); // w1c
            self.usb_bus_reset();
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
                UsbToken::SETUP => {
                    if st.setup_act() {
                        self.usb_pid_handle_setup(0);
                    }
                }
                UsbToken::IN => self.usb_pid_handle_in(st.mask_uis_endp() as u32),
                UsbToken::OUT => {
                    if st.tog_ok() {
                        self.usb_pid_handle_data(st.mask_uis_endp() as u32);
                    }
                }
                _ => {} // SOF
            }
        }
    }

    fn usb_bus_reset(&mut self) {
        let r = regs();
        self.my_address = 0;
        self.reboot_armed = 0;
        self.address_armed = 0;
        r.dev_ad().write(|v| v.set_mask_usb_addr(0));
        for e in &mut self.eps {
            e.count = 0;
            e.toggle_in = 0;
            e.max_len = 0;
            e.opaque = core::ptr::null();
        }
        r.uep01234_ctrl(0).write(|v| {
            v.set_r_tog(false);
            v.set_r_res(EpRxResponse::ACK);
            v.set_t_tog(false);
            v.set_t_res(EpTxResponse::NAK);
        });

        let cb = self.usb_handle_user_in_request;
        for ep in 1..self.eps.len() {
            self.current_endpoint = ep as u32;
            let sendtok = if self.eps[ep].toggle_in != 0 {
                0b01001011
            } else {
                0b11000011
            };
            cb(
                core::ptr::null_mut(),
                core::ptr::null_mut(),
                ep as i32,
                sendtok,
                self,
            );
        }
    }

    fn usb_pid_handle_setup(&mut self, endp: u32) {
        self.current_endpoint = endp;
        let r = regs();
        let mut stall = false;

        {
            let e = &mut self.eps[endp as usize];
            e.toggle_in = 1; // responses start at DATA1
            e.count = 0;
            e.opaque = core::ptr::null();
            e.max_len = 0;

            // The next OUT on EP0 (data stage or status ZLP) always carries DATA1
            r.uep01234_ctrl(endp as usize).modify(|v| v.set_r_tog(true));

            // Snapshot the request (the next SETUP could overwrite the buffer)
            let mut raw = [0u8; 8];
            for (i, b) in raw.iter_mut().enumerate() {
                *b = unsafe { e.staging.add(i).read_volatile() };
            }
            let s = unsafe { &*(raw.as_ptr() as *const UsbUrb) };
            let wvi = s.l_value_lsb_index_msb;
            let w_length = s.w_length;

            // We shift down because we don't care if USB_RECIP_INTERFACE is set or not.
            // Otherwise we have to write extra code to handle each case if it's set or
            // not set, but in general, there's never a situation where we really care.
            let req_shl = s.w_request_type_lsb_request_msb >> 1;
            if req_shl == (0x0921 >> 1) {
                // Class request (Will be writing). This is
                // hid_send_feature_report: the payload follows as an OUT
                // packet on EP0, so no response is armed yet.
                if wvi == 0x000003fd {
                    self.reboot_armed = 1;
                }
            } else if req_shl == (0x0680 >> 1) {
                let (descriptor_addr, descriptor_len) = (self.get_descriptor_info)(wvi);
                if descriptor_len == 0 {
                    // Unknown descriptor type (device qualifier, ...):
                    // STALL rather than answering an empty data stage.
                    stall = true;
                }
                e.opaque = descriptor_addr;
                let sw_len = w_length as u32;
                let el_len = descriptor_len as u32;
                e.max_len = if sw_len < el_len { sw_len } else { el_len };
            } else if req_shl == (0x0500 >> 1) {
                // SET_ADDRESS = 0x05
                self.my_address = wvi;
                self.address_armed = 1;
            } else if req_shl == (0x0900 >> 1) || req_shl == (0x0B00 >> 1) {
                // SET_CONFIGURATION / SET_INTERFACE (wire u16 is
                // bmRequestType | bRequest<<8): nothing to do, the status
                // ZLP below completes the transfer.
            } else if req_shl == (0x0A21 >> 1) || req_shl == (0x0B21 >> 1) {
                // SET_IDLE / SET_PROTOCOL (boot keyboard): accepted, no
                // state kept.
            } else if req_shl == (0x0080 >> 1) {
                // GET_STATUS (device/interface): two zero bytes (bus
                // powered, no remote wakeup).
                e.opaque = (&GET_STATUS_RESP) as *const [u8; 2] as *const u8;
                let sw_len = w_length as u32;
                e.max_len = if sw_len < 2 { sw_len } else { 2 };
            } else {
                stall = true;
            }
        }

        // Arm the response now: the SIE NAKs IN tokens while nothing is armed.
        // (SET_REPORT payloads arm the status stage in `usb_pid_handle_data`.)
        if stall {
            // Unsupported request: STALL both directions until the next SETUP.
            r.uep01234_ctrl(0).write(|v| {
                v.set_t_tog(true);
                v.set_t_res(EpTxResponse::STALL);
                v.set_r_tog(true);
                v.set_r_res(EpRxResponse::STALL);
            });
        } else {
            let (sendtok, opaque, tosend) = {
                let e = &self.eps[endp as usize];
                let sendtok = if e.toggle_in != 0 {
                    0b01001011
                } else {
                    0b11000011
                };
                if e.opaque != core::ptr::null() {
                    let offset = e.count << 3;
                    let remaining = e.max_len.saturating_sub(offset);
                    let tosend = if remaining > ENDPOINT0_SIZE {
                        ENDPOINT0_SIZE
                    } else {
                        remaining
                    };
                    (sendtok, e.opaque.wrapping_add(offset as usize), tosend)
                } else {
                    (sendtok, core::ptr::null(), 0)
                }
            };
            if tosend != 0 {
                unsafe { self.usb_send_data(opaque, tosend, 0, sendtok) };
            } else {
                // Zero-length response: status stage of a control write.
                self.usb_send_empty(sendtok);
            }
        }
    }

    fn usb_pid_handle_in(&mut self, endp: u32) {
        if endp as usize >= self.eps.len() {
            return; // stale INT_ST can report an endpoint we don't have
        }
        self.current_endpoint = endp;
        let r = regs();

        let e = unsafe { self.eps.get_unchecked_mut(endp as usize) };
        // usb_pid_handle_ack folded in: the SIE reports the host's ACK with
        // this same interrupt, so the toggle/count update happens here.
        e.toggle_in ^= 1;
        e.count += 1;
        // Disarm: the packet was consumed. Whatever is staged below re-arms.
        r.uep01234_ctrl(endp as usize)
            .modify(|v| v.set_t_res(EpTxResponse::NAK));

        let sendtok = if e.toggle_in != 0 {
            0b01001011
        } else {
            0b11000011
        };
        if self.reboot_armed == 2 {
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
            let staging = e.staging;
            let e = e as *mut UsbEndpoint;
            (self.usb_handle_user_in_request)(e, staging, endp as i32, sendtok, self);
        } else {
            if self.address_armed != 0 {
                // The status stage of SET_ADDRESS was ACKed: switch addresses.
                self.address_armed = 0;
                r.dev_ad()
                    .write(|v| v.set_mask_usb_addr(self.my_address as u8));
            }
            // Stage the next chunk of the control response (or a ZLP).
            let tsend = e.opaque;
            let offset = e.count << 3;
            let tosend = if (e.max_len - offset) > ENDPOINT0_SIZE {
                ENDPOINT0_SIZE
            } else {
                e.max_len - offset
            };
            let sendnow = tsend.wrapping_add(offset as usize);
            if tosend == 0 {
                self.usb_send_empty(sendtok);
            } else {
                unsafe { self.usb_send_data(sendnow, tosend, 0, sendtok) };
            }
        }
    }

    fn usb_pid_handle_data(&mut self, endp: u32) {
        if endp as usize >= self.eps.len() {
            return;
        }
        self.current_endpoint = endp;
        let r = regs();

        r.uep01234_ctrl(endp as usize)
            .modify(|v| v.set_r_tog(!v.r_tog()));

        let data = self.eps[endp as usize].staging;
        {
            if self.reboot_armed > 0 {
                let data_u32 = data as *const u32;
                if unsafe {
                    endp == 0
                        && (*data_u32) == 0xaa3412fd
                        && (*data_u32.add(1) & 0x00ffffff) == 0x00ddccbb
                } {
                    self.reboot_armed = 2;
                } else {
                    self.reboot_armed = 0;
                }
            }
            if endp == 0 {
                let sendtok = {
                    let e = &self.eps[0];
                    if e.toggle_in != 0 {
                        0b01001011
                    } else {
                        0b11000011
                    }
                };
                self.usb_send_empty(sendtok);
            }
        }
    }
}

fn regs() -> pac::usb::Usbd {
    unsafe { pac::usb::Usbd::from_ptr(pac::USBFS.as_ptr()) }
}

/// One staging buffer per endpoint (as USBFS can't stream from Flash)
#[repr(C, align(4))]
struct EpBuffer([u8; 64]);

// EP0's buffer is shared by both directions at UEP0_DMA + 0.
static mut EP0_BUF: EpBuffer = EpBuffer([0; 64]);
static mut EP1_BUF: EpBuffer = EpBuffer([0; 64]); // keyboard IN

/// GET_STATUS response: bus-powered, no remote wakeup.
static GET_STATUS_RESP: [u8; 2] = [0x00, 0x00];

fn ep_staging(ep: usize) -> *mut u8 {
    match ep {
        0 => (&raw mut EP0_BUF) as *mut u8,
        1 => (&raw mut EP1_BUF) as *mut u8,
        _ => core::ptr::null_mut(),
    }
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

    let ep0 = (&raw const EP0_BUF) as usize;
    let ep1 = (&raw const EP1_BUF) as usize;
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
