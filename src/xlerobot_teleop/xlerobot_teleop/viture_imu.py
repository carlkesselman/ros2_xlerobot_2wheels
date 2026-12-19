#!/usr/bin/env python3
"""The Viture glasses' head tracking over hidraw, without Viture's SDK.

The Luma Pro (35ca:1141) speaks Viture's first protocol (the One's). It has two HID interfaces with one 64-byte
report each way and no report ids: interface 0 streams the IMU, interface 1 (the MCU) takes commands. Worked out
from github.com/mgschwan/viture_virtual_display (viture_connection.c, from the decompiled SDK) and checked on the
Luma Pro on rosie 2026-12-19:

  frame       ff fe (command) / ff fd (MCU reply) / ff fc (IMU), u16 CRC, u16 length n, 8 bytes 0, u16 command id,
              2 bytes 0, data; little-endian. n counts from the command id's 8 zero bytes on: 12 + len(data).
              The CRC is CRC-16/CCITT (poly 0x1021, init 0) over the n + 2 bytes from the length on.
  0x15 [1|0]  IMU stream on / off, sent to the MCU interface, which replies with status 0.
  IMU frame   data: f32 roll, pitch, yaw in degrees, big-endian; at data + 20 four more f32 (big-endian), a unit
              quaternion. About 60 frames a second.

Opening /dev/hidraw* needs the udev rule in docs/operator-station.md.

    python3 viture_imu.py      find the glasses, start the stream and print roll / pitch / yaw for 10 s
"""
import glob
import os
import select
import struct
import time

VENDOR = 0x35CA
IMU_ON = 0x15


def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def command(cmd_id, data=b""):
    buf = bytearray(64)
    buf[0:2] = b"\xff\xfe"
    n = 12 + len(data)
    struct.pack_into("<H", buf, 4, n)
    struct.pack_into("<H", buf, 0x0E, cmd_id)
    buf[0x12:0x12 + len(data)] = data
    struct.pack_into("<H", buf, 2, crc16(buf[4:4 + n + 2]))
    return bytes(buf)


def find_interfaces():
    """{interface number: /dev/hidraw*} of the Viture glasses."""
    found = {}
    for path in sorted(glob.glob("/sys/class/hidraw/hidraw*")):
        try:
            with open(os.path.join(path, "device", "uevent")) as f:
                uevent = f.read()
        except OSError:
            continue
        ids = [ln[7:] for ln in uevent.splitlines() if ln.startswith("HID_ID=")]
        if not ids or int(ids[0].split(":")[1], 16) != VENDOR:
            continue
        # .../3-2.1:1.0/0003:35CA:1141.0002/hidraw/hidrawN: the USB interface is the last field of 3-2.1:1.0
        usb_iface = os.path.basename(os.path.dirname(os.path.realpath(os.path.join(path, "device"))))
        found[int(usb_iface.rsplit(".", 1)[-1])] = "/dev/" + os.path.basename(path)
    return found


class VitureImu:
    """The glasses' orientation. read() gives (roll, pitch, yaw) in degrees, None on timeout."""

    def __init__(self):
        ifaces = find_interfaces()
        if 0 not in ifaces or 1 not in ifaces:
            raise OSError(f"no Viture glasses (found {ifaces or 'none'})")
        self.paths = (ifaces[0], ifaces[1])
        self.imu = os.open(ifaces[0], os.O_RDWR | os.O_NONBLOCK)
        try:
            self.mcu = os.open(ifaces[1], os.O_RDWR | os.O_NONBLOCK)
        except OSError:
            os.close(self.imu)
            raise
        os.write(self.mcu, command(IMU_ON, b"\x01"))

    def close(self):
        try:
            os.write(self.mcu, command(IMU_ON, b"\x00"))
        except OSError:
            pass
        os.close(self.imu)
        os.close(self.mcu)

    def read(self, timeout=0.1):
        ready, _, _ = select.select([self.imu], [], [], timeout)
        if not ready:
            return None
        try:
            d = os.read(self.imu, 64)
        except BlockingIOError:
            return None
        if len(d) < 0x12 + 12 or d[:2] != b"\xff\xfc":
            return None
        n = struct.unpack_from("<H", d, 4)[0]
        if n + 6 > len(d) or crc16(d[4:4 + n + 2]) != struct.unpack_from("<H", d, 2)[0]:
            return None
        return struct.unpack_from(">3f", d, 0x12)


def main():
    imu = VitureImu()
    print(f"viture: IMU {imu.paths[0]}, MCU {imu.paths[1]}")
    end, n, last = time.monotonic() + 10.0, 0, 0.0
    try:
        while time.monotonic() < end:
            rpy = imu.read()
            if rpy is None:
                continue
            n += 1
            if time.monotonic() - last > 0.25:
                last = time.monotonic()
                print("roll {:7.1f}  pitch {:7.1f}  yaw {:7.1f}".format(*rpy), flush=True)
    finally:
        imu.close()
    print(f"{n} frames in 10 s")


if __name__ == "__main__":
    main()
