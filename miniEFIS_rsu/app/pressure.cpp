#include "pressure.h"

#include "miniefis/protocol.h"

namespace pressure {

Reading convert(const AdcMeans &adc, const SensorConfig &c)
{
    Reading r{};
    r.status = 0;

    if(adc.supply < 1.0f || adc.vrefint < 1.0f)
    {
        r.valid = false;
        r.status = protocol::STATUS_SENSOR_FAULT;
        return r;
    }

    // VDDA = vrefint_v x 4095 / vrefint counts, so the pin voltage of the
    // supply divider is supply / vrefint x vrefint_v.
    r.supply_v = adc.supply / adc.vrefint * c.vrefint_v / c.divider_ratio;
    r.ratio = adc.sensor / adc.supply;

    const float span = c.p_max_pa - c.p_min_pa;
    r.pressure_pa = c.p_min_pa + (r.ratio - c.out_min) / (c.out_max - c.out_min) * span;

    const bool supply_bad = r.supply_v < c.supply_min_v || r.supply_v > c.supply_max_v;
    const bool wiring_bad = r.ratio < c.wiring_low || r.ratio > c.wiring_high;
    if(supply_bad || wiring_bad)
    {
        r.valid = false;
        r.status = protocol::STATUS_SENSOR_FAULT;
        return r;
    }

    r.valid = true;
    // A little below zero is normal for a gauge sensor at rest; well below
    // means pitot and static are swapped or the static line is blocked.
    if(r.pressure_pa > c.p_max_pa || r.pressure_pa < c.p_min_pa - 0.05f * span)
        r.status |= protocol::STATUS_OVER_RANGE;
    return r;
}

int32_t to_centi_pa(const Reading &reading)
{
    if(!reading.valid)
        return protocol::I32_NOT_AVAILABLE;
    const float centi = reading.pressure_pa * 100.0f;
    if(centi >= 2.0e9f)
        return 2000000000;
    if(centi <= -2.0e9f)
        return -2000000000;
    return (int32_t)(centi >= 0.0f ? centi + 0.5f : centi - 0.5f);
}

} // namespace pressure
