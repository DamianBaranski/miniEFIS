/*
 * Host tests for AirData: airspeed from the RSU's differential pressure,
 * against standard atmosphere values worked out independently here.
 */

#include "air_data.h"

#include <math.h>
#include <stdio.h>

static int g_failures = 0;
static int g_checks = 0;

static void check_near(float actual, float expected, float tolerance, const char *what)
{
    g_checks++;

    if(fabsf(actual - expected) <= tolerance)
    {
        printf("  ok   %-52s %+10.3f\n", what, actual);
    }
    else
    {
        g_failures++;
        printf("  FAIL %-52s %+10.3f, expected %+.3f +- %.3f\n", what, actual, expected,
               tolerance);
    }
}

static void check_true(bool condition, const char *what)
{
    g_checks++;

    if(condition)
    {
        printf("  ok   %s\n", what);
    }
    else
    {
        g_failures++;
        printf("  FAIL %s\n", what);
    }
}

static const float KT = 0.514444f;

/* The impact pressure a speed makes at sea level: p0 ((1 + 0.2 M^2)^3.5 - 1). */
static float impact_at_sea_level(float speed_ms)
{
    const float mach = speed_ms / 340.294f;
    return 101325.0f * (powf(1.0f + 0.2f * mach * mach, 3.5f) - 1.0f);
}

static void test_indicated(void)
{
    printf("\nindicated airspeed\n");

    check_near(airspeed::indicated(0.0f), 0.0f, 1e-6f, "no impact pressure: 0");
    check_near(airspeed::indicated(-30.0f), 0.0f, 1e-6f, "negative (zero offset): 0");
    check_near(airspeed::indicated(NAN), 0.0f, 1e-6f, "not available: 0");

    const float speeds_kt[] = { 30.0f, 60.0f, 100.0f, 150.0f, 250.0f };

    for(float kt : speeds_kt)
    {
        char what[64];
        snprintf(what, sizeof(what), "%.0f kt round trip, kt", kt);
        check_near(airspeed::indicated(impact_at_sea_level(kt * KT)) / KT, kt, 0.05f, what);
    }

    /* Low speed: Bernoulli, q = rho v^2 / 2, rho0 = 1.225 kg/m^3. */
    check_near(airspeed::indicated(0.5f * 1.225f * 20.0f * 20.0f), 20.0f, 0.03f,
               "20 m/s from rho v^2 / 2");

    /* The bottom of the RSU's 0-1 psi sensor: 42 Pa is about 16 kt. */
    check_near(airspeed::indicated(42.0f) / KT, 16.1f, 0.2f, "42 Pa, kt");

    /* Its top, 6895 Pa: about 205 kt. */
    check_near(airspeed::indicated(6894.76f) / KT, 205.0f, 1.5f, "1 psi, kt");
}

static void test_true(void)
{
    printf("\ntrue airspeed\n");

    const float qc = impact_at_sea_level(50.0f);

    check_near(airspeed::true_airspeed(qc, 101325.0f, 288.15f), 50.0f, 0.02f,
               "sea level standard: TAS = IAS");

    /* 3000 m standard: 70108 Pa, 268.65 K. Density 0.9091 kg/m^3. */
    const float p = 70108.5f, t = 268.65f;
    const float rho = p / (287.053f * t);

    check_near(rho, 0.9091f, 0.0005f, "3000 m standard density");
    check_near(airspeed::standard_temperature_k(p), t, 0.1f, "3000 m standard temperature");
    check_near(airspeed::standard_temperature_k(101325.0f), 288.15f, 0.01f,
               "sea level standard temperature");
    check_near(airspeed::standard_temperature_k(10000.0f), 216.65f, 0.01f,
               "above the tropopause: 216.65 K");

    /* Compressible against Bernoulli at that density: within 0.5 %. */
    const float tas = airspeed::true_airspeed(qc, p, t);
    check_near(tas, sqrtf(2.0f * qc / rho), 0.3f, "50 m/s IAS at 3000 m");
    check_near(tas / 50.0f, sqrtf(1.225f / rho), 0.01f, "the familiar sqrt(rho0 / rho)");

    /* Warmer than standard: faster. */
    check_true(airspeed::true_airspeed(qc, p, t + 20.0f) > tas, "ISA+20: faster");
}

static void test_filter(void)
{
    printf("\nAirData\n");

    AirData air;
    const float dt = 0.01f;
    const float qc = impact_at_sea_level(40.0f);

    air.update(0, false, 101325.0f, NAN, 0.0f, dt);
    check_true(!air.sample().valid, "nothing heard: not valid");

    /* A reading every 5 steps, 20 Hz, with a 30 Pa zero offset. */
    for(int i = 0; i < 200; i++)
    {
        const float reading = qc + 30.0f;
        air.update(i % 5 == 0 ? &reading : 0, false, 101325.0f, NAN, 30.0f, dt);
    }

    AirDataSample s = air.sample();
    check_true(s.valid, "readings coming: valid");
    check_near(s.indicated_ms, 40.0f, 0.05f, "zero offset removed: IAS");
    check_near(s.true_ms, 40.0f, 0.05f, "sea level: TAS the same");
    check_true(!s.temperature_measured, "no OAT: standard temperature");
    check_near(s.temperature_c, 15.0f, 0.01f, "standard temperature at sea level, C");

    /* A step in pressure is smoothed, not followed at once. */
    const float faster = impact_at_sea_level(50.0f);
    air.update(&faster, false, 101325.0f, NAN, 0.0f, dt);
    check_true(air.sample().indicated_ms < 45.0f, "one reading: smoothed");

    for(int i = 0; i < 300; i++)
        air.update(i % 5 == 0 ? &faster : 0, false, 101325.0f, NAN, 0.0f, dt);
    check_near(air.sample().indicated_ms, 50.0f, 0.1f, "after 3 s: there");

    /* OAT from the bus is used for TAS. */
    for(int i = 0; i < 50; i++)
        air.update(i % 5 == 0 ? &faster : 0, false, 101325.0f, 35.0f, 0.0f, dt);
    s = air.sample();
    check_true(s.temperature_measured, "OAT given: measured");
    check_true(s.true_ms > s.indicated_ms, "warm air: TAS above IAS");

    /* No barometer: TAS taken as IAS, and said so. */
    air.update(&faster, false, NAN, NAN, 0.0f, dt);
    s = air.sample();
    check_true(s.true_estimated && s.true_ms == s.indicated_ms, "no static pressure: TAS = IAS");

    /* The RSU goes quiet: invalid after half a second. */
    for(int i = 0; i < 40; i++)
        air.update(0, false, 101325.0f, NAN, 0.0f, dt);
    check_true(air.sample().valid, "0.4 s without a reading: still valid");
    for(int i = 0; i < 20; i++)
        air.update(0, false, 101325.0f, NAN, 0.0f, dt);
    check_true(!air.sample().valid, "0.6 s: not valid");

    /* Back: from the new reading, not smoothed up from the old. */
    const float slow = impact_at_sea_level(20.0f);
    air.update(&slow, false, 101325.0f, NAN, 0.0f, dt);
    check_near(air.sample().indicated_ms, 20.0f, 0.05f, "picked up again at once");

    /* A sensor fault, or "not available": invalid at once. */
    air.update(&slow, true, 101325.0f, NAN, 0.0f, dt);
    check_true(!air.sample().valid, "sensor fault bit: not valid");
    const float none = NAN;
    air.update(&slow, false, 101325.0f, NAN, 0.0f, dt);
    air.update(&none, false, 101325.0f, NAN, 0.0f, dt);
    check_true(!air.sample().valid, "not available: not valid");

    /* Below the zero: 0, never negative. */
    AirData still;
    const float below = -12.0f;
    still.update(&below, false, 101325.0f, NAN, 0.0f, dt);
    check_true(still.sample().valid && still.sample().indicated_ms == 0.0f,
               "slightly negative at rest: 0");
}

int main(void)
{
    test_indicated();
    test_true();
    test_filter();

    printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return (g_failures == 0) ? 0 : 1;
}
