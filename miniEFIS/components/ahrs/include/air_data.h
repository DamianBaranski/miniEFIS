#pragma once

#include "published_snapshot.h"

#include <math.h>

/*
 * Airspeed from the RSU's pitot-static differential pressure.
 *
 * The RSU sends the impact pressure, pitot minus static (CAN 0x100); the
 * display unit turns it into airspeed, as the protocol intends: the zero
 * offset and the static pressure are here, not on the bus.
 *
 *   IAS  indicated - what a mechanical airspeed indicator shows: the
 *        impact pressure through the sea level standard atmosphere
 *        (compressible, subsonic). No position error correction, so it
 *        is also the calibrated airspeed as far as this unit knows.
 *   TAS  true - the same impact pressure at the static pressure and
 *        temperature actually there. The static pressure is the DU's
 *        own barometer; the temperature the OAT from the bus if a probe
 *        sends it, else the standard atmosphere's at that pressure.
 *
 * TAS is what the attitude filter needs (AttitudeFilter::setAirspeed);
 * IAS is what the pilot flies by.
 *
 * Portable, like the rest of this component. update() from one task,
 * sample() from any.
 */

namespace airspeed {

const float SEA_LEVEL_PA = 101325.0f;
const float SEA_LEVEL_K = 288.15f;
const float SEA_LEVEL_SPEED_OF_SOUND_MS = 340.294f;

/* Indicated (calibrated) airspeed for an impact pressure, m/s; 0 at or
 * below zero. */
float indicated(float impact_pa);

/* True airspeed for an impact pressure at a static pressure and an air
 * temperature in kelvin, m/s; 0 at or below zero. */
float true_airspeed(float impact_pa, float static_pa, float temperature_k);

/* The standard atmosphere's temperature at a pressure, kelvin: up to
 * the tropopause, 11 km, and constant above. */
float standard_temperature_k(float static_pa);

} // namespace airspeed

struct AirDataConfig
{
    /* Impact pressure smoothing: the sensor's noise is a few pascals,
     * which near the stall is a knot or two. */
    float smoothing_s = 0.25f;

    /* No reading for this long: no airspeed. The RSU sends at 20 Hz. */
    float timeout_s = 0.5f;
};

struct AirDataSample
{
    bool valid = false;             /* a fresh, fault-free reading */
    float impact_pa = 0.0f;         /* smoothed, zero offset removed */
    float indicated_ms = 0.0f;
    float true_ms = 0.0f;
    bool true_estimated = false;    /* no static pressure: TAS = IAS */
    float temperature_c = 0.0f;     /* used for TAS */
    bool temperature_measured = false;
};

class AirData
{
public:
    AirData() {}
    explicit AirData(const AirDataConfig &config) : m_config(config) {}

    /*
     * One step. `differential_pa` a new reading from the RSU, or NULL if
     * none came since the last step - each reading passed once only;
     * `sensor_fault` its status bit. static_pa and oat_c NAN when not
     * known. zero_pa is what the pitot reads with no airflow.
     */
    void update(const float *differential_pa, bool sensor_fault,
                float static_pa, float oat_c, float zero_pa, float dt_s);

    AirDataSample sample() const { return m_published.read(); }

private:
    AirDataConfig m_config;
    bool m_have = false;
    float m_filtered_pa = 0.0f;
    float m_age_s = 1.0e9f;
    bool m_fault = false;
    PublishedSnapshot<AirDataSample> m_published;
};
