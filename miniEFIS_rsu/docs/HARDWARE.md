# Hardware

What the firmware expects of the board. The pins and constants are in
`common/include/board.h`; change them there if the PCB differs.

## Block diagram

```
 aircraft bus 12 V ──┬── 5 V LDO ──┬── ASDX Vsupply ── ASDX Vout ──┐
 (DB9 pin 9)         │   (clean)   │                               │
                     │             └── 10k/18k ── PA1 (ADC1 ch1)   └── 10k/18k ── PA0 (ADC1 ch0)
                     │                     100 nF to GND                   100 nF to GND
                     └── 3.3 V LDO ── STM32F103C8, SN65HVD230
                                          PA11 CAN_RX ── R  ┐
                                          PA12 CAN_TX ── D  ├ SN65HVD230 ── CANH/CANL (DB9 7/2)
                                          PC13 LED          ┘
                                          PA2 USART2_TX ──── GPS RX   (optional, 3.3 V logic)
                                          PA3 USART2_RX ──── GPS TX
                                          PA13/PA14 SWD, BOOT0 low
                                          8 MHz crystal
```

## Sensor: Honeywell ASDXRRX001PGAA5

Reading the part number:

| Field | Value |
| --- | --- |
| ASDX | TruStability ASDX series, amplified and compensated |
| RR | Package and port style (see the datasheet's ordering guide) |
| X | No special option |
| 001PG | 0 to 1 psi (0 to 6895 Pa), gauge |
| A | Analog output |
| A | Transfer function A: 10 % to 90 % of supply |
| 5 | 5.0 V supply |

Check the pinout, port numbering and bypass capacitor against the
datasheet for the exact package.

**Pneumatics.** The pressure port goes to the **pitot** (total
pressure), the reference port to the **static** line. The sensor then
reads q = pitot - static directly. A gauge part reads positive pressure
on the pressure port only; if the readings go well negative (more than
5 % of span, about -345 Pa) the unit flags over range: pitot and static
swapped, or a blocked line.

**Range.** 1 psi of dynamic pressure is about 106 m/s at sea level: 206
kt or 382 km/h IAS. Above that the output saturates and the unit flags
over range.

**Resolution.** Through the divider, the sensor's 10-90 % span is about
3190 ADC counts: roughly 2.2 Pa per
count. At 30 km/h q is only about 42 Pa, so 20 counts. The ADC
samples about 16 000 times a second and each 50 ms output averages
some 800 samples, which takes the noise below one count. The sensor's
own offset and its drift set the real limit at the slow end. The EFIS
captures the zero offset on the ground (Settings), which removes most
of it.

**Supply.** The ASDX is ratiometric: its output is a fraction of its
own supply. The firmware measures the 5 V supply through an identical
divider and uses the ratio, so neither the exact 5 V nor the divider
value matters, only that both dividers match. Use 0.1 % resistors: a
mismatch is a gain error of the same size. The supply is also checked
against VREFINT: outside 4.75-5.25 V the unit reports a sensor fault.
A 3.3 V variant of the sensor (`...AA3`) would make the dividers
unnecessary; the firmware would then need `divider_ratio` 1 and the
supply window moved.

**Dividers.** 10 k over 18 k (5 V → 3.21 V at the pin, below VDDA even
with the sensor output at its rail), 100 nF from the pin to ground on
both channels. The capacitor feeds the ADC's sampling capacitor and,
with the divider, filters above about 250 Hz. PA0 and PA1 are not 5 V
tolerant in analog mode: never connect the sensor output without the
divider.

**Wiring faults.** An open sensor output reads 0 (the bottom resistor
pulls it down), a short to 5 V reads 100 %. Outside 5-95 % of supply the
unit reports a sensor fault and sends the pressure as "not available".

**Temperature.** The analog ASDX has no temperature output. The
temperature field of `0x100` is sent as "not available" (`0x8000`).

## CAN

* bxCAN on PA11 (RX) / PA12 (TX); `CAN_REMAP_PB8_PB9` in `board.h`
  moves it to PB8/PB9. USB is not used (on the F103 it shares RAM with
  CAN, so they cannot run together anyway).
* A **3.3 V** transceiver: SN65HVD230 or TCAN330, as the protocol asks.
  Not a TJA1050 from 3.3 V.
* 500 kbit/s. From the crystal: 36 MHz / 4, 18 time quanta, sample point
  88.9 %. Without the crystal the unit runs from the internal RC
  oscillator (64 MHz, 87.5 %), reports itself degraded in the heartbeat
  and blinks faster: the RC's tolerance is at the edge of what CAN
  allows.
* 120 ohm termination only if the unit is at a physical end of the bus.
* DB9 per CiA 303-1, as the rest of the bus: 2 CANL, 7 CANH, 3 GND,
  9 +12 V.

## GPS (optional)

* Any NMEA receiver with **3.3 V** logic: a u-blox NEO-6M, NEO-M8N,
  M9 or M10 module, or a MediaTek/ATGM part. PA2 and PA3 are not 5 V
  tolerant: a module with 5 V signals needs a divider on its TX.
* PA2 (USART2_TX) to the module's RX, PA3 (USART2_RX) to its TX, GND,
  and the module's own supply (most breakout boards take 3.3-5 V and
  regulate). PA3 has its pull-up on, so an unplugged module reads idle.
  The module's RX may be left open if it is not a u-blox: nothing else
  is sent to it.
* `GPS_FITTED` in `board.h` turns the GPS node on. Off, USART2 stays
  unused and no `0x702` heartbeat is sent.
* The baud rate is searched (115200, 9600, 38400, 57600, 4800). A u-blox
  is then set to 115200 baud, `GPS_RATE_HZ` fixes a second and GGA,
  RMC, GSA and GST only, in RAM: nothing is saved in the module, and it
  is set up again after its power is cycled. Without its backup battery
  a cold start takes about 30 s to a fix.
* USART2 runs from APB1 (36 MHz) by DMA both ways: DMA1 channel 6 for
  receive, channel 7 for transmit. The ADC keeps channel 1.
* Mount the antenna with a view of the sky, away from the EFIS screen
  and anything switching.

## Power

The 12 V input sees aircraft bus transients: use a regulator rated for
them, with reverse polarity protection and a TVS at the connector. The
sensor's 5 V should be a quiet LDO of its own, not shared with anything
switching; its noise goes straight into the reading (only slow changes
cancel ratiometrically).

## Programming and debug

* SWD on PA13 (SWDIO) and PA14 (SWCLK), plus NRST and GND. `make flash`
  writes bootloader and application with an ST-Link through OpenOCD.
* BOOT0 tied low through a resistor.
* Option bytes: leave `WDG_SW` at its default (software watchdog), see
  `BOOTLOADER.md`. Read protection is optional; the CAN bootloader does
  not need flash to be readable from outside.
* The LED on PC13: 1 Hz blink running, 2 Hz degraded (over range or no
  crystal), steady on sensor fault, 5 Hz in the bootloader.
