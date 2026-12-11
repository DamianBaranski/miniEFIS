// From averaged ADC counts to differential pressure, for a ratiometric
// analog sensor read through a divider. Portable (host tested).
#pragma once

#include <stdint.h>

namespace pressure {

struct SensorConfig {
    // Transfer function: output = supply x (out_min + (out_max - out_min) x
    // (p - p_min) / (p_max - p_min)).
    float p_min_pa;
    float p_max_pa;
    float out_min;   // fraction of supply at p_min
    float out_max;   // fraction of supply at p_max

    // Front end.
    float divider_ratio;   // pin voltage / sensor voltage, same for both dividers
    float vrefint_v;       // internal reference, nominal
    float supply_min_v;    // sensor supply outside this: fault
    float supply_max_v;

    // Output / supply outside this window is not something the sensor
    // produces: open or shorted wiring. Fault.
    float wiring_low;
    float wiring_high;
};

// Honeywell ASDXRRX001PGAA5: 0 to 1 psi gauge, analog, 10 % to 90 % of
// a 5.0 V supply.
constexpr SensorConfig asdx_001pg_5v(float divider_ratio)
{
    return SensorConfig{0.0f,  6894.757f, 0.10f, 0.90f, divider_ratio,
                        1.20f, 4.75f,     5.25f, 0.05f, 0.95f};
}

// Mean ADC counts (12 bit) over one output period.
struct AdcMeans {
    float sensor;
    float supply;
    float vrefint;
};

struct Reading {
    bool valid;          // false: sensor fault, pressure not available
    float pressure_pa;   // pitot minus static
    float ratio;         // sensor output / supply
    float supply_v;      // sensor supply, from VREFINT (about +-3 %)
    uint8_t status;      // protocol::STATUS_* bits
};

Reading convert(const AdcMeans &adc, const SensorConfig &config);

// 0.01 Pa for the DIFF_PRESSURE frame; the "not available" sentinel when
// the reading is not valid.
int32_t to_centi_pa(const Reading &reading);

} // namespace pressure
