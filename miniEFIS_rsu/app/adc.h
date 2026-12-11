// ADC1 scanning the sensor output, the sensor supply and VREFINT without
// pause, DMA into a ring, and every sample summed: about 16 000 sets a
// second, so each 50 ms output averages some 800.
#pragma once

#include <stdint.h>

namespace adc {

struct Sums {
    uint32_t sensor;
    uint32_t supply;
    uint32_t vrefint;
    uint32_t count;
};

void init();

// What has been summed since the last call.
Sums take();

} // namespace adc
