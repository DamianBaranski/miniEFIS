#pragma once

#include "air_data.h"

/*
 * Airspeed on the display unit: the RSU's differential pressure (CAN
 * 0x100), this unit's barometer for the static pressure, the OAT if a
 * probe sends it, and the pitot zero offset kept in the settings - into
 * IAS and TAS (components/ahrs/include/air_data.h, host-tested there).
 *
 * TAS goes to the attitude filter, which subtracts the turn's
 * acceleration with it; IAS and TAS go to the airspeed panel on the
 * horizon (airspeed_widget.h).
 *
 * Threading: airspeed_update() and the zeroing's measurement run in the
 * IMU task; the rest from any task.
 */

/* From the IMU task, every step, before navigation_process_imu(). */
void airspeed_update(float dt_s);

/* The latest, any task. valid is false with no RSU on the bus. */
AirDataSample airspeed_sample(void);

/* True airspeed for the attitude filter: NAN when there is none. */
float airspeed_for_filter(void);

/* The last raw reading, Pa, before the zero offset; false if none is
 * current. For the settings page. */
bool airspeed_raw_pa(float *pa);

/* The RSU is sending, but marks its pressure as faulty or not
 * available: the sensor, its wiring or its supply, not the bus. */
bool airspeed_sensor_fault(void);

/* What the pitot reads with no airflow, Pa: removed from every reading. */
void airspeed_set_zero(float pa);
float airspeed_zero(void);

/* ---- zeroing ------------------------------------------------------------ */

typedef enum {
    AIRSPEED_ZERO_IDLE = 0,
    AIRSPEED_ZERO_MEASURING,
    AIRSPEED_ZERO_DONE,
    AIRSPEED_ZERO_NO_DATA,          /* nothing from the RSU */
    AIRSPEED_ZERO_SENSOR_FAULT,     /* the RSU says its sensor is faulty */
    AIRSPEED_ZERO_UNSTEADY,         /* the reading moved: wind, someone at the pitot */
    AIRSPEED_ZERO_TOO_LARGE,        /* more than a sensor's offset: moving? */
} airspeed_zero_state_t;

/* Larger than this is not an offset - the ASDX's is within 2 % of its
 * 6.9 kPa span, 140 Pa - but airflow: 300 Pa is about 40 kt. */
static const float AIRSPEED_ZERO_MAX_PA = 300.0f;

/*
 * Start measuring the zero: on the ground, engine off, pitot covered or
 * out of the wind. The readings are averaged for two seconds; then the
 * offset is adopted. Call airspeed_zero_poll() every 100 ms or so until
 * it is no longer measuring; on DONE, *zero_pa is the offset adopted,
 * for the caller to save.
 */
void airspeed_zero_start(void);
airspeed_zero_state_t airspeed_zero_poll(float *zero_pa);
