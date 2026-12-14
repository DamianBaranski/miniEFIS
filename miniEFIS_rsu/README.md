# MiniEFIS remote sensor unit (RSU)

The remote sensor unit of the [MiniEFIS](../miniEFIS) CAN bus. It is
the bus's air data node (node 3): an STM32F103 that reads a Honeywell
**ASDXRRX001PGAA5** (0-1 psi gauge, analog, 5 V) plumbed between pitot
and static, and broadcasts the differential pressure for the EFIS to turn into IAS and TAS. With a GPS
receiver on its second serial port it is also the bus's GPS node (node
2). Updated in the aircraft over the same bus, through its own CAN
bootloader.

Bare metal: CMSIS register headers only, no HAL, no RTOS.

## What it sends

As in `../miniEFIS/docs/CAN_PROTOCOL.md`, section 4.1 and 5:

| ID | Rate | Content |
| --- | --- | --- |
| `0x100` DIFF_PRESSURE | 20 Hz | i32 pitot minus static, 0.01 Pa · i16 temperature (always "not available": the analog ASDX has none) · u8 status (bit 0 sensor fault, bit 1 over range) · u8 sequence |
| `0x703` HEARTBEAT | 1 Hz | state (1 running, 2 degraded, 3 fault, 0 in the bootloader), device type 3, firmware version, uptime |

With a GPS receiver fitted (`GPS_FITTED` in `board.h`), as section 4.2:

| ID | Rate | Content |
| --- | --- | --- |
| `0x200` GPS_POSITION | per fix, 5 Hz | latitude, longitude, 1e-7 deg |
| `0x201` GPS_VELOCITY | per fix | ground speed, true track, vertical velocity (from NAV-PVT; "not available" from NMEA alone), fix sequence, fix type |
| `0x202` GPS_ALTITUDE | per fix | altitude MSL, geoid separation, fix sequence |
| `0x203` GPS_QUALITY | 1 Hz | satellites, HDOP, horizontal and vertical accuracy (NAV-PVT, or GST), speed accuracy (NAV-PVT; "not available" from NMEA) |
| `0x204` GPS_TIME | 1 Hz | UTC and milliseconds; flags "time valid" and "date valid" only with a fix, "leap seconds known" when NAV-PVT says the time is fully resolved (never from NMEA) |
| `0x702` HEARTBEAT | 1 Hz | the GPS node's: running with a 3D fix, degraded without one, fault when the receiver is silent; device type 2 |

The three per-fix frames go out in that order as soon as a fix is
complete: with a u-blox, at each UBX NAV-PVT, which carries the whole
fix including the vertical velocity and speed accuracy NMEA lacks;
otherwise when its GGA and RMC have both arrived. Without a fix they
still go out, with fix type 0 and the values as "not available"; with
the receiver silent, nothing but the heartbeat does. The receiver is any
NMEA one at 3.3 V; the baud rate is found by itself. A u-blox (M6 to
M10) is set up at each start for 115200 baud, 5 fixes a second, only
GGA, RMC, GSA and GST, and NAV-PVT (`GPS_SETUP_UBLOX`). A u-blox 6 has
no NAV-PVT and stays on NMEA; if NAV-PVT stops, NMEA takes over after
two fixes. Others send at their own rate, often 1 Hz, below the
protocol's 5-10 Hz. The bootloader is also refused above about 30 kt of
GPS ground speed.

On a sensor fault the pressure goes out as `0x80000000`, "not available",
so the EFIS shows dashes rather than a wrong airspeed. `0x101` OAT is not
sent: there is no probe.

The unit sends and answers only; it has no settings. The zero offset and
the airspeed calibration live on the EFIS, as the protocol intends.

## Requirements

* `arm-none-eabi-gcc` (GNU Arm Embedded, 10 or newer), `cmake` 3.16 or newer, `python3`
* For `make flash`: OpenOCD and an ST-Link
* For `make flash-can` and the monitor: `pip install -r tools/requirements.txt` and a
  USB-CAN adapter python-can drives (the same ones as the MiniEFIS emulators)

## Build

```sh
mkdir -p build && cd build
cmake ..
make                # bootloader, application, signed image, combined hex
make flash          # bootloader + application over SWD (first time)
make flash-can      # application over CAN, through the bootloader
make host-tests     # portable code tested on this PC
```

Options:

| Option | Meaning |
| --- | --- |
| `-DFLASH_SIZE_KB=128` | STM32F103CB (default 64, the C8) |
| `-DCAN_INTERFACE=slcan -DCAN_CHANNEL=/dev/ttyACM0` | Adapter for `flash-can` (default socketcan `can0`) |
| `-DOPENOCD_ARGS="..."` | OpenOCD interface and target; for CKS32/APM32 clones add `-c "set CPUTAPID 0"` before the target |
| `-DARM_TOOLCHAIN_DIR=/opt/arm/bin` | Toolchain not on `PATH` |

Outputs in `build/`:

| File | Use |
| --- | --- |
| `rsu_combined.hex` | Bootloader and signed application: the factory image, over SWD |
| `rsu_app_signed.bin` | The application for `tools/can_flash.py` |
| `rsu_app.elf`, `rsu_bootloader.elf` | For the debugger |

The application's plain `.bin`/`.hex` are **not** signed and the
bootloader will not start them: always flash the signed or combined
files.

## Updating over CAN

From the MiniEFIS: on its web page, "RSU update", choose
`build/rsu_app_signed.bin` and Install. From a PC:

```sh
python3 tools/can_flash.py build/rsu_app_signed.bin                 # socketcan can0
python3 tools/can_flash.py -i slcan -c /dev/ttyACM0 build/rsu_app_signed.bin
python3 tools/can_flash.py --info                                        # just ask
```

The running application restarts into the bootloader on request, but
only below about 30 kt of airspeed. If it does not answer, power-cycle
the unit while the tool waits. `docs/BOOTLOADER.md` has the protocol.

## Bench check

```sh
python3 tools/rsu_monitor.py
```

shows the pressure, the sea-level airspeed it means, the status bits,
sequence gaps and the heartbeat. The MiniEFIS web page (`/can`) shows
the same from the EFIS's side.

## Host tests

`make host-tests`, or without the cross toolchain:

```sh
cmake -B build-host test && cmake --build build-host && ctest --test-dir build-host
```

They check the CRC against zlib, the frame layouts, NMEA parsing (the
checksum, GGA, RMC, GSA, GST, both hemispheres, empty fields), UBX
framing among NMEA and NAV-PVT (fix types, vertical velocity, speed
accuracy, a negative nanosecond, the leap seconds flag, taking over from
NMEA and handing back), the GPS node's fixes and frames with and without
a fix, the u-blox set-up and
the baud rate search, the pressure
conversion (transfer function, ratiometric supply, wiring and supply
faults, over range, the sentinel), the image check, that
`tools/sign_image.py` signs images the bootloader accepts, and the
bootloader's command engine against a simulated F103 flash: sessions,
a full update, bounds and alignment, unerased flash, block timeout and
overrun, a flash error, an interrupted update, an image for another
node. They run under AddressSanitizer and UBSan.

## Layout

```
app/                application: ADC + DMA sampling, pressure conversion, GPS (USART2 +
                    DMA, NMEA, UBX NAV-PVT, u-blox set-up), main loop
bootloader/         bootloader: F103 flash, main loop (its command engine is in ../shared)
common/include/     board wiring, boot request, CAN, clock
common/src/         startup and vector table, clock, bxCAN driver
common/linker/      memory map (generated from the CMake options) and sections
test/               host build and tests of the portable code
tools/              sign_image.py, can_flash.py, rsu_monitor.py
third_party/cmsis/  CMSIS core and STM32F1 device headers (Apache-2.0)
docs/               HARDWARE.md (schematic notes, sensor), BOOTLOADER.md (protocol)

../shared/          shared with the display unit: protocol.h, image header and check,
                    CRC-32, the bootloader's command engine, the node updater
```

## Where to change things

| To change | Edit |
| --- | --- |
| Pins, divider, crystal, CAN pin remap, LED polarity | `common/include/board.h` |
| GPS fitted or not, u-blox set-up, fix rate | `GPS_*` in `common/include/board.h` |
| Baud rates searched, sentences enabled | `app/gps_link.cpp` |
| Sensor range, transfer function, fault thresholds | `asdx_001pg_5v()`, `app/pressure.h` |
| Output rate, CAN IDs, node number | `../shared/include/miniefis/protocol.h` (shared with the display unit) |
| Airspeed above which the bootloader is refused | `ENTER_BOOTLOADER_MAX_PA`, `app/main.cpp` |
| Bootloader listen window after power-up | `LISTEN_WINDOW_MS`, `bootloader/main.cpp` |
| Flash split | `BOOTLOADER_SIZE_KB`, `FLASH_SIZE_KB` in `CMakeLists.txt` |
| Firmware version | `project(... VERSION ...)` in `CMakeLists.txt` |

## Not done yet

* **Static pressure.** The ASDX measures pitot minus static only. The
  EFIS uses its own barometer for static pressure, which reads cabin
  pressure. An absolute sensor on the static line (e.g. an MS5611 or a
  BMP388 on I2C) and a message for it would need adding to the protocol.
* **The MiniEFIS protocol document** names other sensors for the RSU's
  air data (section 4.1).
* Nothing has run on hardware yet: the host tests cover the portable
  code, the drivers (clock, CAN, ADC, flash, GPS UART) are untested.
