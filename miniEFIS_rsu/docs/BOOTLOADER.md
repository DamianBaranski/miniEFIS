# CAN bootloader

The RSU's application is updated over the MiniEFIS CAN bus,
either from the MiniEFIS's own web page ("RSU update",
`../shared/src/node_updater.cpp`) or from a PC with a USB-CAN
adapter (`tools/can_flash.py`). Both speak the protocol below. The
bootloader's side of it, `../shared/src/boot_engine.cpp`, is portable
and not tied to this unit: the EIU can use the same. When a PC
does it, the EFIS ignores the bootloader frames.

## Flash layout (STM32F103C8, 64 KB)

| Address | Size | Contents |
| --- | --- | --- |
| `0x08000000` | 8 KB | Bootloader. Never written by itself |
| `0x08002000` | 56 KB | Application: vector table, then the image header at `+0x100` |
| `0x20000000` | 16 B of RAM | Boot request, left out of both images' RAM (`boot_request.h`) |

`-DFLASH_SIZE_KB=128` builds for an STM32F103CB. The bootloader also reads
the part's real flash size and never uses more than either says.

## Image header

At offset `0x100` of the application (`../shared/include/miniefis/image.h`),
little-endian:

| Offset | Type | Field |
| --- | --- | --- |
| 0 | u32 | Magic `0x5346454D` ("MEFS") |
| 4 | u16 | Header version, 1 |
| 6 | u8 | Device type, 3 (air data), as in the heartbeat |
| 7 | u8 | Reserved |
| 8 | u32 | Image size in bytes, a multiple of 8 |
| 12 | u32 | CRC-32 (zlib) of the image, with this field read as 0 |
| 16 | u8 x 3 | Firmware version major, minor, patch |
| 19 | u8 | Reserved |
| 20 | char[16] | Build, e.g. `git describe` |

The linker leaves size and CRC at 0; `tools/sign_image.py` pads the
binary and fills them in after every build. The bootloader starts an
application only if the magic, device type and size are right, the
initial stack pointer is in RAM, the reset vector is inside the image,
and the CRC matches. An unsigned image, one cut short by a failed update
or one for another node never runs.

## When the bootloader stays

After any reset the bootloader:

1. stays, if the application asked for it (Enter received, below);
2. stays, if there is no valid application;
3. otherwise listens for **150 ms**. An Enter command in that time keeps
   it; if none comes it starts the application.

Step 3 is the way back in when an application is valid but does not
answer: keep sending Enter and power-cycle the unit (`can_flash.py`
does exactly that). In the bootloader the LED blinks fast (5 Hz) and the
heartbeat (`0x703`) says state 0 "booting", with the **bootloader's**
version.

## Messages

Node `n` is 3 for the RSU. The IDs sit above the heartbeats
(`0x700`-`0x70F`) and below anything else in use, so they never delay
flight data.

| ID | Direction | Content |
| --- | --- | --- |
| `0x740 + n` BOOT_CMD | host → node | Command, byte 0 is the opcode |
| `0x750 + n` BOOT_RSP | node → host | Response: byte 0 opcode, byte 1 status, DLC 8 |
| `0x760 + n` BOOT_DATA | host → node | Image data for the current Write, 1-8 bytes per frame |

### Commands

| Op | Command | Response |
| --- | --- | --- |
| `0x01` Enter | `01 'B' 'O' 'O' 'T'` | `01 st blMaj blMin flags devType u16 maxImageKB` |
| `0x02` Erase | `02 00 00 00 u32 size` | `02 st 00 00 u32 bytesErased` |
| `0x03` Write | `03 00 u16 len u32 offset`, then `len` bytes on BOOT_DATA | `03 st u16 len u32 crc32(block)` |
| `0x04` Verify | `04` | `04 st check 00 u32 crc32(image)` |
| `0x05` Run | `05` | `05 st`, then the application starts |

* **Enter** opens a session; nothing else is accepted before it
  (`NoSession`). Flags: bit 0 application valid, bit 1 answered by the
  bootloader. The **application** answers Enter too, with bit 1 clear,
  and restarts into the bootloader. It refuses with `Busy` while the
  differential pressure is above 150 Pa (about 30 kt), so the unit can
  never be taken off line in flight.
* **Erase** erases the pages that `size` bytes need, from the start of
  the application, header page first.
* **Write** offsets are from the start of the application. `len` is even
  and at most 1024, `offset` even, and the range erased and inside the
  region. The data follows straight after the command; the node writes
  the block once it has all of it, reads it back, and answers with the
  CRC of what is now in flash. If data stops for 1 s it answers
  `Timeout` (with the byte count received) and nothing was written: the
  block can be sent again.
* **Verify** runs the full image check. `check`: 0 ok, 1 no header, 2
  wrong device, 3 bad size, 4 bad vectors, 5 bad CRC.
* **Run** starts the application if Verify would pass.

### Status

| Code | Meaning |
| --- | --- |
| 0 | Ok |
| 1 | Unknown command |
| 2 | Bad argument: out of the region, misaligned, too long, wrong key |
| 3 | No session (or: the application answered something only the bootloader does) |
| 4 | Flash error: erase or program failed, or the read-back differs |
| 5 | Not erased: the target bytes are not 0xFF (erase first) |
| 6 | Timeout: block data stopped arriving |
| 7 | Invalid image |
| 8 | Busy: the application refuses, the aircraft looks airborne |
| 9 | Data overrun: more data than the Write announced |

### Update sequence

```
host                               node
Enter (repeated every 20 ms) --->  application: Ok, flags 0x01 -> resets
Enter                        --->  bootloader: Ok, flags 0x02|valid
Erase(size)                  --->  ... Ok (up to ~2 s for 56 KB)
Write(len, 0) + data frames  --->  Ok, CRC          (compare, repeat per 1 KB)
...
Verify                       --->  Ok, CRC
Run                          --->  Ok -> application starts
```

A failed or interrupted update leaves the header page erased or the CRC
wrong, so the unit stays in the bootloader and can simply be flashed
again.

## Watchdog

The application starts the independent watchdog (about 500 ms). A
system reset stops it, so the bootloader, which runs without one, is not
interrupted while erasing. That holds as long as the `WDG_SW` option bit
stays at its default (software watchdog); with the hardware watchdog
option set the bootloader would be reset in the middle of an erase.
