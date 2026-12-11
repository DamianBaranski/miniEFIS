// System clock: 72 MHz from the 8 MHz crystal, or 64 MHz from the internal
// RC oscillator when the crystal does not start.
#pragma once

#include <stdint.h>

namespace sysclk {

struct Info {
    uint32_t sysclk_hz;
    uint32_t apb1_hz;   // CAN clock
    uint32_t apb2_hz;
    bool from_crystal;  // false: internal RC, CAN timing less accurate
};

// Sets up flash wait states, PLL and bus dividers. Safe to call straight
// after reset or after the bootloader's deinit().
Info init();

// Back to the reset state: 8 MHz HSI, PLL and HSE off.
void deinit();

const Info &info();

// Free running cycle counter (DWT), works without interrupts.
void cycle_counter_start();
uint32_t cycles();
inline uint32_t cycles_per_ms() { return info().sysclk_hz / 1000; }

void delay_ms(uint32_t ms);

} // namespace sysclk
