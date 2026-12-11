// Board wiring and fixed hardware facts. Everything that depends on how
// the PCB is built lives here (docs/HARDWARE.md has the schematic notes).
#pragma once

#include <stdint.h>

namespace board {

// ---- Clock --------------------------------------------------------------
// 8 MHz crystal on OSC_IN/OSC_OUT (as on the "blue pill"). Without it the
// unit runs from the internal oscillator and reports itself degraded.
constexpr uint32_t HSE_HZ = 8000000;

// ---- CAN (bxCAN, SN65HVD230 or TCAN330 transceiver at 3.3 V) -------------
// false: CAN_RX PA11, CAN_TX PA12 (USB is not used, so they are free)
// true:  CAN_RX PB8,  CAN_TX PB9  (AFIO remap)
constexpr bool CAN_REMAP_PB8_PB9 = false;
constexpr uint32_t CAN_BITRATE = 500000;

// ---- Status LED -----------------------------------------------------------
// PC13, lit when the pin is low (blue pill).
constexpr bool LED_ACTIVE_LOW = true;

// ---- Analog front end -------------------------------------------------------
// ASDXRRX001PGAA5 output (0.5-4.5 V on a 5 V supply) on PA0 through a
// divider, the 5 V sensor supply on PA1 through an identical divider.
// Both see the same ratio, so output / supply is the sensor's ratiometric
// output, whatever the divider and the exact 5 V.
constexpr uint8_t ADC_CH_SENSOR = 0;   // PA0
constexpr uint8_t ADC_CH_SUPPLY = 1;   // PA1
constexpr uint8_t ADC_CH_VREFINT = 17; // internal reference, gives VDDA

// Divider: R_top 10k, R_bottom 18k, 0.1 %: 5 V -> 3.21 V at the pin.
constexpr float DIVIDER_RATIO = 18.0f / (10.0f + 18.0f);

// ---- GPS receiver (optional) -------------------------------------------------
// On USART2: PA2 TX to the receiver's RX, PA3 RX from its TX, 3.3 V logic
// (PA2/PA3 are not 5 V tolerant). With it fitted the unit is also the
// bus's GPS node (node 2). The baud rate is found by itself.
constexpr bool GPS_FITTED = true;
// Set up a u-blox (M6 to M10) at each start: 115200 baud, GPS_RATE_HZ,
// GGA RMC GSA GST only. false: take the receiver as it comes (it then
// needs GGA and RMC on, and GSA and GST for 2D/3D and accuracy).
constexpr bool GPS_SETUP_UBLOX = true;
constexpr uint16_t GPS_RATE_HZ = 5;  // protocol: 5-10; a NEO-6M manages 5

} // namespace board
