#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "altitude_controller.h"
#include "flight_controller.h"
#include "quad_model.h"
#include "sensor_model.h"

#define DT 0.002f /* 500 Hz control loop */

static int nearly_equal(float a, float b, float tolerance)
{
    return fabsf(a - b) < tolerance;
}

typedef struct {
    float final_altitude;
    float peak_altitude;
    float lowest_altitude_after_climb;
    float throttle_std;
    float min_throttle_seen;
    float max_throttle_seen;
} RunResult;

/*
 * Fly the full stack: sensor model -> attitude controller + altitude
 * controller -> mixer -> quad model.
 *
 * roll_command_deg is applied between 6 s and 9 s to test lift loss.
 */
static RunResult fly(
    const QuadParams *params,
    float assumed_hover,
    float target_altitude,
    float roll_command_deg,
    float seconds,
    int use_altitude_control,
    const SensorConfig *sensor_config
)
{
    QuadModel quad;
    quad_init(&quad, params, 0.0f, 0.0f);

    SensorModel sensor;
    sensor_model_init(&sensor, sensor_config, 2024);

    FlightController attitude;
    flight_controller_init_3d(&attitude, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    AltitudeController altitude;
    altitude_controller_init(&altitude, assumed_hover);

    RunResult r = { 0 };
    r.min_throttle_seen = 1.0f;
    r.lowest_altitude_after_climb = 1e9f;

    double sum = 0.0;
    double sum_sq = 0.0;
    int count = 0;

    int steps = (int)(seconds / DT);

    for (int i = 0; i < steps; i++) {
        float t = i * DT;

        float roll_target =
            (t >= 6.0f && t < 9.0f) ? roll_command_deg : 0.0f;

        ImuSample imu = sensor_model_read_imu(&sensor, &quad, DT);
        float baro = sensor_model_read_altitude(&sensor, &quad);

        float throttle = assumed_hover;

        if (use_altitude_control) {
            throttle = altitude_controller_update(
                &altitude, target_altitude, baro,
                attitude.attitude.roll, attitude.attitude.pitch, DT);
        }

        FlightControllerOutput out = flight_controller_update_3d(
            &attitude, &imu, roll_target, 0.0f, 0.0f, throttle, DT);

        quad_step(&quad, out.motors, DT);

        r.peak_altitude = fmaxf(r.peak_altitude, quad.altitude);
        r.min_throttle_seen = fminf(r.min_throttle_seen, throttle);
        r.max_throttle_seen = fmaxf(r.max_throttle_seen, throttle);

        if (t > 4.0f) {
            r.lowest_altitude_after_climb =
                fminf(r.lowest_altitude_after_climb, quad.altitude);

            sum += throttle;
            sum_sq += (double)throttle * throttle;
            count++;
        }
    }

    r.final_altitude = quad.altitude;

    if (count > 0) {
        double mean = sum / count;
        r.throttle_std = (float)sqrt(sum_sq / count - mean * mean);
    }

    return r;
}

static void test_climbs_to_target_and_settles(void)
{
    QuadParams p = quad_default_params();
    SensorConfig ideal = sensor_ideal_config();

    RunResult r = fly(&p, quad_hover_throttle(&p), 1.5f, 0.0f, 8.0f, 1, &ideal);

    assert(nearly_equal(r.final_altitude, 1.5f, 0.05f));
    assert(r.peak_altitude < 1.5f + 0.3f);
}

static void test_holds_altitude_through_a_bank(void)
{
    QuadParams p = quad_default_params();
    SensorConfig ideal = sensor_ideal_config();
    float hover = quad_hover_throttle(&p);

    RunResult held = fly(&p, hover, 2.0f, 20.0f, 12.0f, 1, &ideal);

    /* Lift lost while banked is put back. */
    assert(held.lowest_altitude_after_climb > 2.0f - 0.25f);
    assert(nearly_equal(held.final_altitude, 2.0f, 0.1f));
}

static void test_fixed_throttle_sinks_in_a_bank(void)
{
    /*
     * Baseline for the test above: the same bank on fixed hover
     * throttle, starting from 2 m, loses height and never recovers.
     */
    QuadParams p = quad_default_params();
    float hover = quad_hover_throttle(&p);

    QuadModel quad;
    quad_init(&quad, &p, 0.0f, 0.0f);
    quad.altitude = 2.0f;
    MotorOutputs start = { hover, hover, hover, hover };
    quad.motor_state = start;

    FlightController attitude;
    flight_controller_init_3d(&attitude, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    for (int i = 0; i < (int)(3.0f / DT); i++) {
        ImuSample imu = imu_simulate_attitude_3d(
            quad.roll_angle, quad.pitch_angle,
            quad.roll_rate, quad.pitch_rate, quad.yaw_rate);
        FlightControllerOutput out = flight_controller_update_3d(
            &attitude, &imu, 20.0f, 0.0f, 0.0f, hover, DT);
        quad_step(&quad, out.motors, DT);
    }

    assert(quad.altitude < 2.0f - 0.5f);
}

static void test_learns_heavier_aircraft(void)
{
    /* Real aircraft is 20 % heavier than the controller assumes. */
    QuadParams assumed = quad_default_params();
    QuadParams real = assumed;
    real.mass_kg = 1.2f;

    SensorConfig ideal = sensor_ideal_config();

    RunResult r = fly(&real, quad_hover_throttle(&assumed),
                      1.5f, 0.0f, 20.0f, 1, &ideal);

    assert(nearly_equal(r.final_altitude, 1.5f, 0.05f));
}

static void test_noisy_barometer_gives_smooth_throttle(void)
{
    QuadParams p = quad_default_params();
    SensorConfig noisy = sensor_default_config();

    RunResult r = fly(&p, quad_hover_throttle(&p), 1.5f, 0.0f, 12.0f, 1, &noisy);

    assert(nearly_equal(r.final_altitude, 1.5f, 0.25f));

    /*
     * 10 cm baro noise plus rotor vibration must not shake the motors.
     * Measured about 0.020 (2 % of full throttle) with the default
     * gains; this guards against regressions.
     */
    assert(r.throttle_std < 0.025f);
}

static void test_throttle_stays_within_limits(void)
{
    QuadParams p = quad_default_params();
    SensorConfig ideal = sensor_ideal_config();

    RunResult r = fly(&p, quad_hover_throttle(&p), 50.0f, 0.0f, 3.0f, 1, &ideal);

    assert(r.max_throttle_seen <= 0.9f + 1e-6f);
    assert(r.min_throttle_seen >= 0.1f - 1e-6f);
}

static void test_tilt_compensation_raises_throttle(void)
{
    AltitudeController level;
    AltitudeController banked;

    altitude_controller_init(&level, 0.5f);
    altitude_controller_init(&banked, 0.5f);

    float t_level = altitude_controller_update(&level, 1.0f, 1.0f, 0.0f, 0.0f, DT);
    float t_banked = altitude_controller_update(&banked, 1.0f, 1.0f, 30.0f, 0.0f, DT);

    assert(nearly_equal(t_level, 0.5f, 1e-4f));
    assert(nearly_equal(t_banked, 0.5f / cosf(30.0f * 3.14159265f / 180.0f), 1e-3f));
}

static void test_tilt_compensation_is_limited(void)
{
    AltitudeController c;
    altitude_controller_init(&c, 0.3f);

    /* At 85 degrees cos is ~0.09; the limit keeps the divisor at 0.5. */
    float t = altitude_controller_update(&c, 1.0f, 1.0f, 85.0f, 0.0f, DT);

    assert(nearly_equal(t, 0.6f, 1e-3f));
}

static void test_zero_dt_returns_hover(void)
{
    AltitudeController c;
    altitude_controller_init(&c, 0.45f);

    assert(altitude_controller_update(&c, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f) == 0.45f);
}

int main(void)
{
    test_tilt_compensation_raises_throttle();
    test_tilt_compensation_is_limited();
    test_zero_dt_returns_hover();
    test_throttle_stays_within_limits();
    test_climbs_to_target_and_settles();
    test_fixed_throttle_sinks_in_a_bank();
    test_holds_altitude_through_a_bank();
    test_learns_heavier_aircraft();
    test_noisy_barometer_gives_smooth_throttle();

    printf("All altitude controller tests passed.\n");
    return 0;
}
