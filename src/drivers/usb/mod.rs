pub mod descriptors;
pub mod usb;
use crate::drivers::buttons::{Button, Buttons};
use crate::hal;
use crate::hal::{Peri, pac, peripherals::*};

use qingke_rt::interrupt;
use usb::UsbIf;

use core::mem::MaybeUninit;
static mut USB_IF: MaybeUninit<UsbIf<5>> = MaybeUninit::uninit();

#[interrupt]
fn USBFS() {
    // IMPORTANT: Keep latency low here
    #[allow(static_mut_refs)]
    unsafe {
        USB_IF.assume_init_mut().usb_interrupt_handler()
    };
}

pub fn init(dp: Peri<'static, PC17>, dm: Peri<'static, PC16>) {
    pac::RCC.apb2pcenr().modify(|w| {
        w.set_afioen(true);
        w.set_iopcen(true);
    });

    let _usb_dp = hal::gpio::Input::new(dp, hal::gpio::Pull::Up);
    let _usb_dm = hal::gpio::Input::new(dm, hal::gpio::Pull::None);
    pac::AFIO.ctlr().modify(|w| {
        w.set_usb_phy_v33(true); // direct VDD PHY output and pull-up (VDD = 3.3 V)
        w.set_udp_pue(0b11); // 1.5 kΩ pull-up on UDP
        w.set_udm_pue(0);
        w.set_usb_ioen(true);
    });

    // Peripheral reset + clock enable.
    pac::RCC.ahbrstr().modify(|w| w.set_usbfsrst(true));
    pac::RCC.ahbrstr().modify(|w| w.set_usbfsrst(false));
    pac::RCC.ahbpcenr().modify(|w| w.set_usbfsen(true));

    let usb_if = UsbIf::new(
        |endp, sendtok, usbif| {
            if endp == 1 {
                let mut tsajoystick_keyboard: [u8; 8] = [0x00; 8];
                let mut nextkc = tsajoystick_keyboard.iter_mut().skip(2);
                // Keyboard (8 bytes)
                if Buttons::get(Button::R) {
                    *nextkc.next().unwrap() = 0x4f; // Right
                }
                if Buttons::get(Button::L) {
                    *nextkc.next().unwrap() = 0x50; // Left
                }
                usbif.usb_send_data(endp, &tsajoystick_keyboard, sendtok);
            }
        },
        |endp, data, usbif| {
            // Echo: Just pipe the data back
            if endp == 2 {
                let tok = usbif.usb_in_toggle(3);
                usbif.usb_send_data(3, data, tok);
            }
        },
        descriptors::get_descriptor_info,
    );

    unsafe {
        #[allow(static_mut_refs)]
        USB_IF.write(usb_if);
    }

    usb::usbfs_init();
}
