#!/usr/bin/env python3
"""
Flash the RSU's application over the MiniEFIS CAN bus, through
its bootloader (docs/BOOTLOADER.md).

    pip install python-can
    python3 tools/can_flash.py build/rsu_app_signed.bin            # socketcan can0
    python3 tools/can_flash.py -i slcan -c /dev/ttyACM0 build/rsu_app_signed.bin
    python3 tools/can_flash.py -i seeedstudio -c /dev/ttyUSB0 build/rsu_app_signed.bin
    python3 tools/can_flash.py --info                                   # just ask

It sends Enter until the unit answers from its bootloader: a running
application restarts into the bootloader by itself (unless the airspeed is
above about 30 kt). A unit whose application does not answer is caught
by switching it off and on while this waits: the bootloader listens for
150 ms after every power-up.

The image must be the signed one (rsu_app_signed.bin): the
bootloader starts nothing whose header lacks its size and CRC.
Adapters and their quirks are as for the MiniEFIS emulators
(../miniEFIS/tools/gps_emulator.py).
"""

import argparse
import binascii
import struct
import sys
import time

import can

NODE = 3
CMD_ID, RSP_ID, DATA_ID = 0x740 + NODE, 0x750 + NODE, 0x760 + NODE

OP_ENTER, OP_ERASE, OP_WRITE, OP_VERIFY, OP_RUN = 1, 2, 3, 4, 5
STATUS = {0: "ok", 1: "unknown command", 2: "bad argument", 3: "no session",
          4: "flash error", 5: "not erased", 6: "timeout", 7: "invalid image",
          8: "busy (airborne?)", 9: "data overrun"}
CHECK = {0: "ok", 1: "no header", 2: "wrong device", 3: "bad size", 4: "bad vectors",
         5: "bad CRC"}
FLAG_APP_VALID, FLAG_IN_BOOTLOADER = 1, 2
BLOCK = 1024
DEVICE_AIR_DATA = 3


class FlashError(Exception):
    pass


class Link:
    def __init__(self, bus, gap_s):
        self.bus = bus
        self.gap_s = gap_s

    def send(self, arb_id, data):
        self.bus.send(can.Message(arbitration_id=arb_id, data=bytes(data), is_extended_id=False))
        if self.gap_s:
            time.sleep(self.gap_s)

    def response(self, op, timeout):
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return None
            msg = self.bus.recv(left)
            if msg is None:
                return None
            if msg.arbitration_id == RSP_ID and not msg.is_extended_id and \
                    len(msg.data) >= 2 and msg.data[0] == op:
                return bytes(msg.data)

    def command(self, op, payload=b"", timeout=1.0):
        self.send(CMD_ID, bytes([op]) + payload)
        rsp = self.response(op, timeout)
        if rsp is None:
            raise FlashError(f"no answer to command {op}")
        if rsp[1] != 0:
            raise FlashError(f"command {op}: {STATUS.get(rsp[1], rsp[1])}")
        return rsp


def enter(link, wait_s):
    print(f"Waiting for the bootloader of node {NODE} (up to {wait_s:.0f} s; "
          "power-cycle the unit if it does not answer)...")
    end = time.monotonic() + wait_s
    told = False
    while time.monotonic() < end:
        link.send(CMD_ID, b"\x01BOOT")
        rsp = link.response(OP_ENTER, 0.02)
        if rsp is None:
            continue
        if rsp[1] == 8:
            raise FlashError("the application refused: differential pressure says airborne")
        if rsp[4] & FLAG_IN_BOOTLOADER:
            major, minor, flags, device = rsp[2], rsp[3], rsp[4], rsp[5]
            max_kb = struct.unpack_from("<H", rsp, 6)[0]
            print(f"Bootloader {major}.{minor}, device type {device}, room for {max_kb} KB, "
                  f"application {'valid' if flags & FLAG_APP_VALID else 'not valid'}")
            return device, max_kb * 1024
        if not told:
            print(f"Application {rsp[2]}.{rsp[3]} answered, restarting into the bootloader")
            told = True
    raise FlashError("no answer from the bootloader")


def write_block(link, offset, block):
    link.send(CMD_ID, struct.pack("<BBHI", OP_WRITE, 0, len(block), offset))
    for i in range(0, len(block), 8):
        link.send(DATA_ID, block[i:i + 8])
    rsp = link.response(OP_WRITE, 2.0)
    if rsp is None:
        raise FlashError(f"no answer to the block at {offset:#x}")
    if rsp[1] != 0:
        raise FlashError(f"block at {offset:#x}: {STATUS.get(rsp[1], rsp[1])}")
    crc = struct.unpack_from("<I", rsp, 4)[0]
    if crc != binascii.crc32(block) & 0xFFFFFFFF:
        raise FlashError(f"block at {offset:#x}: CRC differs after writing")


def flash(link, image):
    link.command(OP_ERASE, struct.pack("<BBBI", 0, 0, 0, len(image)), timeout=10.0)
    for offset in range(0, len(image), BLOCK):
        block = image[offset:offset + BLOCK]
        for attempt in range(3):
            try:
                write_block(link, offset, block)
                break
            except FlashError as e:
                # Only a block that never reached the flash can be sent again.
                if "timeout" not in str(e) and "overrun" not in str(e) and \
                        "no answer" not in str(e) or attempt == 2:
                    raise
                print(f"  {e}, again")
        done = min(offset + BLOCK, len(image))
        print(f"\r  {done * 100 // len(image):3d} %  {done}/{len(image)} bytes", end="", flush=True)
    print()
    rsp = link.command(OP_VERIFY, timeout=2.0)
    print(f"Verified, CRC {struct.unpack_from('<I', rsp, 4)[0]:08x}")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("image", nargs="?", help="signed application binary")
    p.add_argument("-i", "--interface", default="socketcan")
    p.add_argument("-c", "--channel", default="can0")
    p.add_argument("-b", "--bitrate", type=int, default=500000)
    p.add_argument("--gap-ms", type=float, default=None,
                   help="pause after each frame (default 2 for seeedstudio, else 0)")
    p.add_argument("--wait", type=float, default=30.0, help="seconds to wait for the bootloader")
    p.add_argument("--info", action="store_true", help="enter the bootloader, report, start again")
    p.add_argument("--no-run", action="store_true", help="stay in the bootloader afterwards")
    args = p.parse_args()
    if not args.image and not args.info:
        p.error("give an image, or --info")

    image = b""
    if args.image:
        with open(args.image, "rb") as f:
            image = f.read()
        magic, _ver, device, _r, size, crc = struct.unpack_from("<IHBBII", image, 0x100)
        if magic != 0x5346454D:
            sys.exit("no image header: use the signed application binary")
        if device != DEVICE_AIR_DATA:
            sys.exit(f"image is for device type {device}, not the RSU")
        if size != len(image) or size == 0:
            sys.exit("image not signed, or truncated: use rsu_app_signed.bin")
        print(f"{args.image}: {size} bytes, CRC {crc:08x}")

    gap = args.gap_ms if args.gap_ms is not None else (2.0 if args.interface == "seeedstudio" else 0.0)
    kwargs = {"interface": args.interface, "channel": args.channel}
    if args.interface != "socketcan":
        kwargs["bitrate"] = args.bitrate
    bus = can.Bus(**kwargs)
    # Only the bootloader's answers: the rest of the bus is not of interest.
    bus.set_filters([{"can_id": RSP_ID, "can_mask": 0x7FF, "extended": False}])
    link = Link(bus, gap / 1000.0)
    try:
        device, room = enter(link, args.wait)
        if device != DEVICE_AIR_DATA:
            raise FlashError(f"node {NODE} is device type {device}, not the RSU")
        if image:
            if len(image) > room:
                raise FlashError(f"image is {len(image)} bytes, the unit has room for {room}")
            flash(link, image)
        if not args.no_run:
            link.command(OP_RUN)
            print("Application started")
    except FlashError as e:
        sys.exit(f"Failed: {e}")
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
