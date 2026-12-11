#!/usr/bin/env python3
"""
Fill in the application image header (size and CRC-32) so the bootloader
accepts the image, and build the combined bootloader + application hex for
SWD flashing.

The header sits at offset 0x100 (../shared/include/miniefis/image.h):

    u32 magic "MEFS", u16 header version, u8 device type, u8 reserved,
    u32 image size, u32 image CRC-32, u8 major, minor, patch, reserved,
    char build[16]

The CRC is zlib's CRC-32 over the whole image, padded with 0xFF to a
multiple of 8 bytes, with the CRC field read as zero.

    sign_image.py --app rsu_app.bin --base 0x08002000 --out rsu_app_signed
        [--bootloader rsu_bootloader.bin --combined rsu_combined.hex]
"""

import argparse
import binascii
import struct
import sys

HEADER_OFFSET = 0x100
HEADER_FORMAT = "<IHBBIIBBBB16s"
HEADER_MAGIC = 0x5346454D
HEADER_VERSION = 1
CRC_FIELD_OFFSET = HEADER_OFFSET + 12


def image_crc(data: bytes) -> int:
    zeroed = data[:CRC_FIELD_OFFSET] + b"\0\0\0\0" + data[CRC_FIELD_OFFSET + 4:]
    return binascii.crc32(zeroed) & 0xFFFFFFFF


def sign(app: bytes) -> bytes:
    if len(app) < HEADER_OFFSET + struct.calcsize(HEADER_FORMAT):
        sys.exit("image too short to hold a header")
    data = bytearray(app)
    data += b"\xff" * (-len(data) % 8)
    (magic, version, device, _r0, _size, _crc, major, minor, patch, _r1, build) = \
        struct.unpack_from(HEADER_FORMAT, data, HEADER_OFFSET)
    if magic != HEADER_MAGIC or version != HEADER_VERSION:
        sys.exit("no image header at offset 0x100: is this the application binary?")
    struct.pack_into("<I", data, HEADER_OFFSET + 8, len(data))
    struct.pack_into("<I", data, CRC_FIELD_OFFSET, image_crc(bytes(data)))
    return bytes(data)


def describe(data: bytes) -> str:
    (_m, _v, device, _r0, size, crc, major, minor, patch, _r1, build) = \
        struct.unpack_from(HEADER_FORMAT, data, HEADER_OFFSET)
    build = build.split(b"\0")[0].decode(errors="replace")
    return (f"device {device}, version {major}.{minor}.{patch} ({build}), "
            f"{size} bytes, CRC {crc:08x}")


def to_ihex(data: bytes, base: int) -> str:
    lines = []
    upper = None
    for offset in range(0, len(data), 16):
        address = base + offset
        if address >> 16 != upper:
            upper = address >> 16
            record = struct.pack(">BHBH", 2, 0, 4, upper)
            lines.append(":" + record.hex().upper() + f"{(-sum(record)) & 0xFF:02X}")
        chunk = data[offset:offset + 16]
        record = struct.pack(">BHB", len(chunk), address & 0xFFFF, 0) + chunk
        lines.append(":" + record.hex().upper() + f"{(-sum(record)) & 0xFF:02X}")
    lines.append(":00000001FF")
    return "\n".join(lines) + "\n"


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--app", required=True, help="application binary from objcopy")
    p.add_argument("--base", required=True, type=lambda s: int(s, 0),
                   help="address the application is linked to")
    p.add_argument("--out", required=True, help="output name, without extension")
    p.add_argument("--bootloader", help="bootloader binary, for --combined")
    p.add_argument("--combined", help="write bootloader + application as Intel hex")
    args = p.parse_args()

    with open(args.app, "rb") as f:
        signed = sign(f.read())
    with open(args.out + ".bin", "wb") as f:
        f.write(signed)
    with open(args.out + ".hex", "w") as f:
        f.write(to_ihex(signed, args.base))
    print(f"{args.out}.bin: {describe(signed)}")

    if args.combined:
        if not args.bootloader:
            sys.exit("--combined needs --bootloader")
        with open(args.bootloader, "rb") as f:
            boot = f.read()
        room = args.base - 0x08000000
        if len(boot) > room:
            sys.exit(f"bootloader is {len(boot)} bytes, only {room} fit before the application")
        combined = boot + b"\xff" * (room - len(boot)) + signed
        with open(args.combined, "w") as f:
            f.write(to_ihex(combined, 0x08000000))
        print(f"{args.combined}: bootloader {len(boot)} bytes + application")


if __name__ == "__main__":
    main()
