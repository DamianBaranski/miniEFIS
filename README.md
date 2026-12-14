# MiniEFIS system

A small electronic flight instrument and the boxes that feed it, on one
CAN bus. Everything is in this repository: the firmware of each unit,
the code they share, their host tests and tools.

```
                 CAN 2.0A, 500 kbit/s, 120 ohm at both ends
  ═══╤══════════════════════════╤══════════════════════════╤═══
     │                          │                          │
 ┌───┴───────────┐      ┌───────┴────────┐        ┌────────┴───────┐
 │ DU  node 1    │      │ RSU  nodes 3+2 │        │ EIU  node 4/5  │
 │ display unit  │      │ remote sensor  │        │ engine         │
 │ ESP32-S3,     │      │ unit, STM32F103│        │ interface unit │
 │ round 480x480 │      │ pitot-static   │        │ (not built     │
 │ IMU, mag, baro│      │ + GPS receiver │        │  yet)          │
 └───────────────┘      └────────────────┘        └────────────────┘
   miniEFIS/              miniEFIS_rsu/             emulated by
                                                    miniEFIS/tools/
                                                    eiu_emulator.py
```

| Unit | What it does | Directory |
| --- | --- | --- |
| **DU**, display unit | The instrument: horizon, altimeter, turn coordinator, compass, HSI, engine and cylinders, with its own IMU, magnetometer and barometer. Receives everything on the bus; sends only to update a node's firmware. Web page over Wi-Fi for routes, charts, the log and updates | [`miniEFIS/`](miniEFIS/README.md) |
| **RSU**, remote sensor unit | Pitot-static differential pressure (node 3) and, with a receiver fitted, the GPS (node 2). Has a CAN bootloader | [`miniEFIS_rsu/`](miniEFIS_rsu/README.md) |
| **EIU**, engine interface unit | Engine 1 (node 4), engine 2 (node 5): RPM, pressures, temperatures, fuel. The protocol is defined; the hardware is not built yet | `miniEFIS/tools/eiu_emulator.py` |

The DU turns the RSU's pressure into IAS and TAS. TAS also goes to its
attitude filter, which subtracts a turn's acceleration with it, so the
horizon holds its bank through long turns.

## Layout

```
miniEFIS/        DU firmware (ESP-IDF), its host tests, PC tools, the bus protocol
                 (docs/CAN_PROTOCOL.md) and a user description in Polish (docs/OPIS_PL.md)
miniEFIS_rsu/    RSU firmware (bare-metal STM32F103), bootloader, host tests, flashing tools
shared/          code every unit builds: protocol.h, the image header, CRC-32, the
                 bootloader's command engine and the node updater - with its own tests
```

One change to the protocol means changing `shared/include/miniefis/protocol.h`
and rebuilding every unit, in one commit.

## Documents

| Topic | Where |
| --- | --- |
| The bus: wiring, identifiers, every message | [`miniEFIS/docs/CAN_PROTOCOL.md`](miniEFIS/docs/CAN_PROTOCOL.md) |
| The DU: screens, estimation, settings, web page | [`miniEFIS/README.md`](miniEFIS/README.md) |
| The RSU: hardware, build, flashing | [`miniEFIS_rsu/README.md`](miniEFIS_rsu/README.md), [`docs/HARDWARE.md`](miniEFIS_rsu/docs/HARDWARE.md) |
| Updating a node over the bus | [`miniEFIS_rsu/docs/BOOTLOADER.md`](miniEFIS_rsu/docs/BOOTLOADER.md) |
| The shared code | [`shared/README.md`](shared/README.md) |
| For pilots, in Polish | [`miniEFIS/docs/OPIS_PL.md`](miniEFIS/docs/OPIS_PL.md) |

## Wiring in short

One linear bus, stubs under 0.3 m, 120 ohm at its two physical ends
only, twisted pair for CANH/CANL plus +12 V and ground. Every node needs
a **3.3 V** transceiver (SN65HVD230, TCAN330): a 5 V part run from 3.3 V
receives but cannot drive its acknowledge. Details and the DB9 pinout in
`CAN_PROTOCOL.md`, section 1.

## Building

Each unit builds on its own; neither needs the other's toolchain.

```sh
# DU: ESP-IDF, installed by the configure step if missing
cd miniEFIS && mkdir -p build && cd build && cmake .. && make
make flash

# RSU: arm-none-eabi-gcc
cd miniEFIS_rsu && mkdir -p build && cd build && cmake .. && make
make flash          # bootloader + application over SWD, the first time
```

If ESP-IDF's environment check stops on Python package versions
(`click`, `cryptography`, `pyparsing` newer than it pins), either run its
`install.sh` again or build with the check relaxed:

```sh
IDF_PYTHON_CHECK_CONSTRAINTS=no cmake ..
```

## Tests

Everything portable is tested on the PC, no hardware needed:

```sh
cmake -S miniEFIS/test     -B build-host/du     && cmake --build build-host/du     && ctest --test-dir build-host/du
cmake -S miniEFIS_rsu/test -B build-host/rsu    && cmake --build build-host/rsu    && ctest --test-dir build-host/rsu
cmake -S shared/test       -B build-host/shared && cmake --build build-host/shared && ctest --test-dir build-host/shared
```

| Suite | Covers |
| --- | --- |
| `miniEFIS/test` | Attitude filter (turns with and without airspeed), vertical channel, airspeed, magnetometer calibration, turn coordinator, navigator, mounting, routes |
| `miniEFIS_rsu/test` | Pressure conversion, NMEA and UBX NAV-PVT, the GPS node, protocol packing, image check, `sign_image.py`, the bootloader's command engine |
| `shared/test` | The DU's node updater against the bootloader's engine over a simulated bus and flash |

## Updating firmware

| Unit | How |
| --- | --- |
| DU | Its web page, Firmware update, `build/miniefis.bin`; or `make flash` over USB-serial |
| RSU | The DU's web page, RSU update, `build/rsu_app_signed.bin`, over the CAN bus; or `tools/can_flash.py` from a PC with a USB-CAN adapter; or SWD |

The RSU only updates on the ground: above about 30 kt of airspeed or GPS
ground speed it refuses.

## Testing without hardware on the bus

`miniEFIS/tools/gps_emulator.py` (with `--gpx` to fly a route) and
`miniEFIS/tools/eiu_emulator.py` send the GPS and engine messages
through any USB-CAN adapter python-can drives;
`miniEFIS_rsu/tools/rsu_monitor.py` shows what an RSU sends.

## History

This repository joined two: `miniEFIS` (the DU, whose history is kept
here under `miniEFIS/`) and `miniEFIS_rsu`. The old `.git` directories
are kept, untracked, in `.legacy-git/`.
