use usbd_hid::descriptor::generator_prelude::*;
use utf16_lit::utf16;

#[gen_hid_descriptor(
    (collection = APPLICATION, usage_page = GENERIC_DESKTOP, usage = KEYBOARD) = {
        (usage_page = KEYBOARD, usage_min = 0xE0, usage_max = 0xE7) = {
            #[packed_bits 8] #[item_settings data,variable,absolute] modifier=input;
        };
        (usage_min = 0x00, usage_max = 0xFF) = {
            #[item_settings constant,variable,absolute] reserved=input;
        };
        (usage_page = LEDS, usage_min = 0x01, usage_max = 0x05) = {
            #[packed_bits 5] #[item_settings data,variable,absolute] leds=output;
        };
        (usage_page = KEYBOARD, usage_min = 0x00, usage_max = 0xDD) = {
            #[item_settings data,array,absolute] keycodes=input;
        };
    }
)]
#[allow(dead_code)]
pub struct KeyboardReport {
    pub modifier: u8,
    pub reserved: u8,
    pub leds: u8,
    pub keycodes: [u8; 6],
}
// We need this value for the CONFIG_DESCRIPTOR, unfortunately there is no way
// to get the hid descriptor statically. Thus hardcode it here and verify that it matches later on.
// How do you get the real length without guessing? I just made a separate project that printed it

const KBD_DESC_LEN: usize = 69;

#[unsafe(link_section = ".rodata")]
static DEVICE_DESCRIPTOR: [u8; 18] = [
    18, // Length
    1,  // Type (Device)
    0x10, 0x01, // Spec
    0xEF, // Device Class (Miscellaneous: composite device using IAD)
    0x02, // Device Subclass (Common Class)
    0x01, // Device Protocol  (Interface Association Descriptor)
    0x08, // Max packet size for EP0 (This has to be 8 because of the USB
    // Low-Speed Standard)
    0x09, 0x12, // ID Vendor
    0x03, 0xd0, // ID Product
    0x02, 0x00, // ID Rev
    1,    // Manufacturer string
    2,    // Product string
    3,    // Serial string
    1,    // Max number of configurations
];

/// Composite CDC-ACM + HID boot keyboard
#[unsafe(link_section = ".rodata")]
static CONFIG_DESCRIPTOR: [u8; 100] = [
    // configuration descriptor, USB spec 9.6.3, page 264-266, Table 9-10
    9, // bLength;
    2, // bDescriptorType;
    0x64,
    0x00, // wTotalLength (100)
    0x03, // bNumInterfaces (CDC control, CDC data, HID)
    0x01, // bConfigurationValue
    0x00, // iConfiguration
    0x80, // bmAttributes (bus powered)
    0x64, // bMaxPower (200mA)
    // IAD: the CDC function spans interfaces 0 and 1
    8,
    0x0B, // bLength, bDescriptorType (IAD)
    0,    // bFirstInterface
    2,    // bInterfaceCount
    0x02, // bFunctionClass (CDC)
    0x02, // bFunctionSubClass (ACM)
    0x01, // bFunctionProtocol (AT commands)
    0,    // iFunction
    // Interface 0: CDC control
    9,
    4,    // bLength, bDescriptorType (Interface)
    0,    // bInterfaceNumber
    0,    // bAlternateSetting
    1,    // bNumEndpoints
    0x02, // bInterfaceClass (CDC Communication)
    0x02, // bInterfaceSubClass (ACM)
    0x01, // bInterfaceProtocol (AT commands)
    0,    // iInterface
    // CDC header functional descriptor
    5,
    0x24,
    0x00,
    0x10,
    0x01, // bcdCDC 1.10
    // Call management: data interface is 1
    5,
    0x24,
    0x01,
    0x00,
    0x01,
    // ACM: supports line coding and serial state
    4,
    0x24,
    0x02,
    0x02,
    // Union: master interface 0, slave interface 1
    5,
    0x24,
    0x06,
    0x00,
    0x01,
    // CDC notification endpoint (EP4 IN, interrupt)
    7,    // bLength
    0x05, // bDescriptorType (Endpoint)
    0x84, // Endpoint Address
    0x03, // Attributes (interrupt)
    0x08,
    0x00, // Size (8 bytes)
    10,   // Interval (ms)
    // Interface 1: CDC data
    9,
    4,    // bLength, bDescriptorType (Interface)
    1,    // bInterfaceNumber
    0,    // bAlternateSetting
    2,    // bNumEndpoints
    0x0A, // bInterfaceClass (CDC Data)
    0x00, // bInterfaceSubClass
    0x00, // bInterfaceProtocol
    0,    // iInterface
    // Bulk OUT endpoint (EP2)
    7,
    0x05,
    0x02,
    0x02,
    0x40,
    0x00,
    0x00, // 64 bytes
    // Bulk IN endpoint (EP3)
    7,
    0x05,
    0x83,
    0x02,
    0x40,
    0x00,
    0x00, // 64 bytes
    // Interface 2: HID boot keyboard
    9,    // bLength
    4,    // bDescriptorType
    2,    // bInterfaceNumber
    0,    // bAlternateSetting
    1,    // bNumEndpoints
    0x03, // bInterfaceClass (0x03 = HID)
    0x01, // bInterfaceSubClass (boot)
    0x01, // bInterfaceProtocol (keyboard)
    0,    // iInterface
    9,    // bLength
    0x21, // bDescriptorType (HID)
    0x10,
    0x01, // bcd 1.1
    0x00, // country code
    0x01, // Num descriptors
    0x22, // DescriptorType[0] (HID)
    KBD_DESC_LEN as u8,
    0x00,
    7,    // endpoint descriptor (For endpoint 1)
    0x05, // Endpoint Descriptor (Must be 5)
    0x81, // Endpoint Address
    0x03, // Attributes
    0x08,
    0x00, // Size (8 bytes)
    10,   // Interval Number of milliseconds between polls.
];

// A simple helper struct to mimic the C memory layout.
#[repr(C, packed)]
struct UsbStringDesc<const N: usize> {
    b_length: u8,
    b_descriptor_type: u8,
    w_string: [u16; N],
}

// Helper to create the struct
const fn make_string<const N: usize>(s: &[u16; N]) -> UsbStringDesc<N> {
    UsbStringDesc {
        b_length: (2 * N + 2) as u8, // Includes the descriptor type and length
        b_descriptor_type: 3,        // STRING type
        w_string: *s,
    }
}

// Define your strings manually as UTF-16 arrays
static STR_LANG: UsbStringDesc<1> = make_string(&[0x0409]); // English
static STR_MANUF: UsbStringDesc<5> = make_string(&utf16!("FS-EI"));
static STR_PROD: UsbStringDesc<12> = make_string(&utf16!("Xmas Card 25"));
static STR_SERIAL: UsbStringDesc<0> = make_string(&utf16!(""));
static STR_ERR: UsbStringDesc<1> = make_string(&utf16!("E"));

/// View a string descriptor struct as the raw bytes to transmit.
fn str_desc<const N: usize>(s: &'static UsbStringDesc<N>) -> &'static [u8] {
    unsafe { core::slice::from_raw_parts(s as *const _ as *const u8, s.b_length as usize) }
}

pub fn get_descriptor_info(value: u16, index: u16) -> Option<&'static [u8]> {
    match (value, index) {
        (0x0100, 0x0000) => Some(&DEVICE_DESCRIPTOR),
        (0x0200, 0x0000) => Some(&CONFIG_DESCRIPTOR),
        // For HID Report (0x22), we use the generated desc from the struct above
        (0x2200, _) => Some(KeyboardReport::desc()),
        (0x0300, 0x0000) => Some(str_desc(&STR_LANG)),
        (0x0301, 0x0409) => Some(str_desc(&STR_MANUF)),
        (0x0302, 0x0409) => {
            if KeyboardReport::desc().len() != KBD_DESC_LEN {
                Some(str_desc(&STR_ERR))
            } else {
                Some(str_desc(&STR_PROD))
            }
        }
        (0x0303, 0x0409) => Some(str_desc(&STR_SERIAL)),
        _ => None,
    }
}
