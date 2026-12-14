#include "airspeed.h"

#include "can_bus.h"
#include "navigation.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#include <math.h>

static const char *TAG = "airspeed";

/* Zeroing: 40 readings at the RSU's 20 Hz, two seconds. */
static const int ZERO_READINGS = 40;
static const float ZERO_SPREAD_PA = 20.0f;     /* still air: a few Pa of noise */
static const float ZERO_NO_DATA_S = 1.0f;

/* Updated in the IMU task, read anywhere through its snapshot. */
static AirData s_air;
static uint32_t s_last_count = 0;

static volatile float s_zero_pa = 0.0f;

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static float s_raw_pa = NAN;
static int64_t s_raw_us = 0;
static int64_t s_fault_us = -1000000;   /* last reading marked faulty */

static airspeed_zero_state_t s_zero_state = AIRSPEED_ZERO_IDLE;
static int s_zero_count = 0;
static float s_zero_sum = 0.0f;
static float s_zero_min = 0.0f;
static float s_zero_max = 0.0f;
static float s_zero_wait_s = 0.0f;

/* From the IMU task: one raw reading towards the zero; `faulty` a
 * reading came that the RSU marks as such. */
static void zero_add(const float *raw, bool faulty, float dt_s)
{
    portENTER_CRITICAL(&s_lock);

    if(s_zero_state == AIRSPEED_ZERO_MEASURING)
    {
        if(faulty)
        {
            s_zero_state = AIRSPEED_ZERO_SENSOR_FAULT;
        }
        else if(raw == NULL)
        {
            s_zero_wait_s += dt_s;

            if(s_zero_wait_s > ZERO_NO_DATA_S)
                s_zero_state = AIRSPEED_ZERO_NO_DATA;
        }
        else if(s_zero_count < ZERO_READINGS)
        {
            s_zero_wait_s = 0.0f;
            s_zero_min = (s_zero_count == 0 || *raw < s_zero_min) ? *raw : s_zero_min;
            s_zero_max = (s_zero_count == 0 || *raw > s_zero_max) ? *raw : s_zero_max;
            s_zero_sum += *raw;
            s_zero_count++;

            if(s_zero_max - s_zero_min > ZERO_SPREAD_PA)
                s_zero_state = AIRSPEED_ZERO_UNSTEADY;
        }
    }

    portEXIT_CRITICAL(&s_lock);
}

void airspeed_update(float dt_s)
{
    can_air_data_t air;
    can_oat_t oat;
    can_bus_get_air(&air, &oat);

    const int64_t now_us = esp_timer_get_time();

    /* Each reading once: the filter smooths over readings, not steps. */
    const bool fresh = air.stamp.count != s_last_count &&
                       can_fresh(&air.stamp, now_us, CAN_PERIOD_AIR_MS);
    s_last_count = air.stamp.count;

    const bool fault = (air.status & 0x01) != 0;
    const bool usable = fresh && !fault && !isnan(air.diff_pa);

    const bool faulty = fresh && !usable;

    if(usable || faulty)
    {
        portENTER_CRITICAL(&s_lock);
        if(usable)
        {
            s_raw_pa = air.diff_pa;
            s_raw_us = now_us;
        }
        else
        {
            s_fault_us = now_us;
        }
        portEXIT_CRITICAL(&s_lock);
    }

    zero_add(usable ? &air.diff_pa : NULL, faulty, dt_s);

    float static_pa = NAN;
    if(!navigation_barometer(&static_pa, NULL))
        static_pa = NAN;

    const float oat_c = can_fresh(&oat.stamp, now_us, CAN_PERIOD_OAT_MS) ? oat.oat_c : NAN;

    s_air.update(fresh ? &air.diff_pa : NULL, fault, static_pa, oat_c, s_zero_pa, dt_s);
}

AirDataSample airspeed_sample(void)
{
    return s_air.sample();
}

float airspeed_for_filter(void)
{
    const AirDataSample air = s_air.sample();

    return air.valid ? air.true_ms : NAN;
}

bool airspeed_raw_pa(float *pa)
{
    portENTER_CRITICAL(&s_lock);
    const float raw = s_raw_pa;
    const int64_t at = s_raw_us;
    portEXIT_CRITICAL(&s_lock);

    if(isnan(raw) || esp_timer_get_time() - at > 500000)
        return false;

    *pa = raw;
    return true;
}

bool airspeed_sensor_fault(void)
{
    portENTER_CRITICAL(&s_lock);
    const int64_t at = s_fault_us;
    portEXIT_CRITICAL(&s_lock);

    return esp_timer_get_time() - at <= 500000;
}

void airspeed_set_zero(float pa)
{
    if(!(fabsf(pa) <= AIRSPEED_ZERO_MAX_PA))
    {
        ESP_LOGW(TAG, "ignoring a pitot zero of %.0f Pa", pa);
        return;
    }

    s_zero_pa = pa;
}

float airspeed_zero(void)
{
    return s_zero_pa;
}

void airspeed_zero_start(void)
{
    portENTER_CRITICAL(&s_lock);
    s_zero_state = AIRSPEED_ZERO_MEASURING;
    s_zero_count = 0;
    s_zero_sum = 0.0f;
    s_zero_wait_s = 0.0f;
    portEXIT_CRITICAL(&s_lock);

    ESP_LOGI(TAG, "measuring the pitot zero");
}

airspeed_zero_state_t airspeed_zero_poll(float *zero_pa)
{
    portENTER_CRITICAL(&s_lock);
    const airspeed_zero_state_t state = s_zero_state;
    const bool measured = state == AIRSPEED_ZERO_MEASURING && s_zero_count >= ZERO_READINGS;
    const float mean = s_zero_count > 0 ? s_zero_sum / s_zero_count : 0.0f;
    portEXIT_CRITICAL(&s_lock);

    if(!measured)
        return state;

    airspeed_zero_state_t result = AIRSPEED_ZERO_DONE;

    if(fabsf(mean) > AIRSPEED_ZERO_MAX_PA)
    {
        result = AIRSPEED_ZERO_TOO_LARGE;
        ESP_LOGW(TAG, "pitot zero of %.0f Pa refused: airflow?", mean);
    }
    else
    {
        s_zero_pa = mean;
        if(zero_pa != NULL)
            *zero_pa = mean;
        ESP_LOGI(TAG, "pitot zero %.1f Pa", mean);
    }

    portENTER_CRITICAL(&s_lock);
    s_zero_state = result;
    portEXIT_CRITICAL(&s_lock);

    return result;
}
