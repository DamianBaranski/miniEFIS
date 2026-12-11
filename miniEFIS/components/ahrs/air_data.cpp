#include "air_data.h"

namespace airspeed {

/* Dry air. */
static const float GAMMA = 1.4f;
static const float GAS_CONSTANT = 287.053f;     /* J/(kg K) */
static const float LAPSE_RATE = 0.0065f;        /* K/m, troposphere */
static const float GRAVITY = 9.80665f;
static const float TROPOPAUSE_K = 216.65f;

/*
 * Subsonic compressible flow (St Venant): impact pressure qc at static
 * pressure p is a speed of a sqrt(5 ((qc / p + 1)^(2/7) - 1)), a the
 * speed of sound there. 5 is 2 / (gamma - 1), 2/7 is (gamma - 1) / gamma.
 */
static float speed(float impact_pa, float static_pa, float speed_of_sound_ms)
{
    if(!(impact_pa > 0.0f) || !(static_pa > 0.0f))
        return 0.0f;

    const float ratio = powf(impact_pa / static_pa + 1.0f, 2.0f / 7.0f) - 1.0f;

    return speed_of_sound_ms * sqrtf(5.0f * ratio);
}

float indicated(float impact_pa)
{
    return speed(impact_pa, SEA_LEVEL_PA, SEA_LEVEL_SPEED_OF_SOUND_MS);
}

float true_airspeed(float impact_pa, float static_pa, float temperature_k)
{
    if(!(temperature_k > 0.0f))
        return 0.0f;

    return speed(impact_pa, static_pa, sqrtf(GAMMA * GAS_CONSTANT * temperature_k));
}

float standard_temperature_k(float static_pa)
{
    if(!(static_pa > 0.0f))
        return SEA_LEVEL_K;

    /* T = T0 (p / p0)^(R L / g). */
    const float t = SEA_LEVEL_K *
        powf(static_pa / SEA_LEVEL_PA, GAS_CONSTANT * LAPSE_RATE / GRAVITY);

    return t < TROPOPAUSE_K ? TROPOPAUSE_K : t;
}

} // namespace airspeed

void AirData::update(const float *differential_pa, bool sensor_fault,
                     float static_pa, float oat_c, float zero_pa, float dt_s)
{
    m_age_s += dt_s;

    if(differential_pa != 0)
    {
        /* Smoothed over the time since the last reading, not the step:
         * readings come at the RSU's 20 Hz, steps at the IMU's rate. */
        const float elapsed = m_age_s;
        m_age_s = 0.0f;
        m_fault = sensor_fault || isnan(*differential_pa);

        if(!m_fault)
        {
            const float impact = *differential_pa - zero_pa;

            if(!m_have)
            {
                m_filtered_pa = impact;
                m_have = true;
            }
            else
            {
                m_filtered_pa += (impact - m_filtered_pa) *
                                 (elapsed / (m_config.smoothing_s + elapsed));
            }
        }
    }

    AirDataSample out;

    out.valid = m_have && !m_fault && m_age_s <= m_config.timeout_s;

    if(!out.valid)
    {
        /* Picked up again from the first reading, not from a stale one. */
        if(m_age_s > m_config.timeout_s)
            m_have = false;

        m_published.publish(out);
        return;
    }

    const float impact = m_filtered_pa > 0.0f ? m_filtered_pa : 0.0f;

    out.impact_pa = m_filtered_pa;
    out.indicated_ms = airspeed::indicated(impact);

    if(static_pa > 0.0f)
    {
        out.temperature_measured = !isnan(oat_c);

        const float kelvin = out.temperature_measured
            ? oat_c + 273.15f
            : airspeed::standard_temperature_k(static_pa);

        out.temperature_c = kelvin - 273.15f;
        out.true_ms = airspeed::true_airspeed(impact, static_pa, kelvin);
    }
    else
    {
        out.true_ms = out.indicated_ms;
        out.true_estimated = true;
    }

    m_published.publish(out);
}
