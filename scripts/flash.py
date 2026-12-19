#!/usr/bin/env python3

import os
import sys
import time

APP_VID = 0x1209
APP_PID = 0xD003
HID_INTERFACE = 2
BOOTLOADER_MAGIC = bytes([0xFD, 0x12, 0x34, 0xAA, 0xBB, 0xCC, 0xDD])

ISP_VID = 0x4348
ISP_PID = 0x55E0


def try_reboot() -> None:
    try:
        import usb.core
    except ImportError:
        print("flash.py: pyusb not installed, skipping reboot", file=sys.stderr)
        return

    try:
        dev = usb.core.find(idVendor=APP_VID, idProduct=APP_PID)
    except Exception as exc:
        print(f"flash.py: USB lookup failed ({exc}), skipping reboot", file=sys.stderr)
        return

    if dev is None:
        return

    print("flash.py: requesting reboot to bootloader...", file=sys.stderr)
    detached = False
    try:
        if dev.is_kernel_driver_active(HID_INTERFACE):
            dev.detach_kernel_driver(HID_INTERFACE)
            detached = True
        # SET_REPORT (0x09), Class | Interface | Out (0x21), Feature report 0xFD, iface 2.
        dev.ctrl_transfer(0x21, 0x09, 0x03FD, HID_INTERFACE, BOOTLOADER_MAGIC, timeout=500)
    except usb.core.USBError as exc:
        # The device may reset immediately after ACKing the status ZLP.
        print(f"flash.py: control transfer ended with {exc} (continuing)", file=sys.stderr)
    finally:
        if detached:
            try:
                dev.attach_kernel_driver(HID_INTERFACE)
            except usb.core.USBError:
                pass
        try:
            import usb.util

            usb.util.dispose_resources(dev)
        except Exception:
            pass

    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        try:
            if usb.core.find(idVendor=ISP_VID, idProduct=ISP_PID) is not None:
                return
        except Exception:
            pass
        time.sleep(0.1)

    print("flash.py: bootloader did not appear within 3 s, running wchisp anyway", file=sys.stderr)


def main() -> None:
    try_reboot()
    os.execvp("wchisp", ["wchisp", "flash", *sys.argv[1:]])


if __name__ == "__main__":
    main()
