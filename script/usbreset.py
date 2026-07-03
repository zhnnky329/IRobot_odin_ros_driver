#!/usr/bin/env python3
"""Software USB reset for the Odin (2207:0019) device.

Use this when the driver starts but the device streams 0 bytes and
soft-detaches (the device firmware is stuck in a post-session state).
It issues a USBDEVFS_RESET ioctl, equivalent to physically replugging
the device, so the next `ros2 launch` streams normally.

No sudo required as long as the udev rule sets MODE="0666" on the
device (see 99-odin-usb.rules in the README). The script locates the
device by vendor/product id, so no paths are hardcoded.

Usage:
    python3 usbreset.py
"""
import fcntl
import glob
import os
import sys

VENDOR_ID = "2207"
PRODUCT_ID = "0019"

# USBDEVFS_RESET == _IO('U', 20)
USBDEVFS_RESET = (ord("U") << 8) | 20


def find_device():
    """Return (busnum, devnum) for the Odin device, or None if absent."""
    for d in glob.glob("/sys/bus/usb/devices/*"):
        try:
            vid = open(os.path.join(d, "idVendor")).read().strip()
            pid = open(os.path.join(d, "idProduct")).read().strip()
        except OSError:
            continue
        if vid == VENDOR_ID and pid == PRODUCT_ID:
            busnum = int(open(os.path.join(d, "busnum")).read())
            devnum = int(open(os.path.join(d, "devnum")).read())
            return busnum, devnum
    return None


def main():
    busdev = find_device()
    if not busdev:
        print(f"Device {VENDOR_ID}:{PRODUCT_ID} not found. Is it plugged in?")
        return 2

    path = "/dev/bus/usb/%03d/%03d" % busdev
    print(f"Resetting {VENDOR_ID}:{PRODUCT_ID} at {path} ...")
    try:
        fd = os.open(path, os.O_WRONLY)
    except PermissionError:
        print(f"Permission denied opening {path}.")
        print("Check the udev rule sets MODE=\"0666\", or run with sudo.")
        return 1
    try:
        fcntl.ioctl(fd, USBDEVFS_RESET, 0)
    finally:
        os.close(fd)
    print("Reset OK. You can now (re)start the driver.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
