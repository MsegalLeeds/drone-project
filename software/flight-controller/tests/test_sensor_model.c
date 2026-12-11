#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "flight_controller.h"
#include "imu.h"
#include "quad_model.h"
#include "sensor_model.h"

static int nearly_equal(float a, float b, float tolerance)
{
    return fabsf(a - b) < tolerance;
}

static void hovering_quad(QuadModel *quad)
{
    quad_init(quad, 0, 0.0f, 0.0f);
    quad->altitude = 3.0f;

    float hover = quad_hover_throttle(&quad->params);
    MotorOutputs m = { hover, hover, hover, hover };
    quad->motor_state = m;
}

static void test_ideal_sensor_matches_ideal_imu(void)
{
    QuadModel quad;
    quad_init(&quad, 0, 12.0f, -4.0f);
    quad.roll_rate = 3.0f;

    SensorConfig ideal = sensor_ideal_config();
    SensorModel sensor;
    sensor_model_init(&sensor, &ideal, 1);

    ImuSample expected = imu_simulate_attitude_3d(12.0f, -4.0f, 3.0f, 0.0f, 0.0f);
    ImuSample actual = sensor_model_read_imu(&sensor, &quad, 0.001f);

    assert(nearly_equal(actual.gyro_x, expected.gyro_x, 1e-5f));
    assert(nearly_equal(actual.accel_y, expected.accel_y, 1e-5f));
    assert(nearly_equal(actual.accel_z, expected.accel_z, 1e-5f));
}

static void test_same_seed_repeats_exactly(void)
{
    QuadModel quad;
    hovering_quad(&quad);

    SensorModel a;
    SensorModel b;
    sensor_model_init(&a, 0, 42);
    sensor_model_init(&b, 0, 42);

    for (int i = 0; i < 100; i++) {
        ImuSample sa = sensor_model_read_imu(&a, &quad, 0.001f);
        ImuSample sb = sensor_model_read_imu(&b, &quad, 0.001f);
        assert(sa.gyro_x == sb.gyro_x);
        assert(sa.accel_z == sb.accel_z);
    }
}

static void test_gaussian_has_unit_spread(void)
{
    SensorModel sensor;
    sensor_model_init(&sensor, 0, 7);

    double sum = 0.0;
    double sum_sq = 0.0;
    int n = 20000;

    for (int i = 0; i < n; i++) {
        double g = sensor_model_gaussian(&sensor);
        sum += g;
        sum_sq += g * g;
    }

    double mean = sum / n;
    double var = sum_sq / n - mean * mean;

    assert(fabs(mean) < 0.03);
    assert(fabs(var - 1.0) < 0.05);
}

static void test_gyro_bias_appears_in_average(void)
{
    QuadModel quad;
    hovering_quad(&quad);

    SensorConfig config = sensor_default_config();
    config.gyro_bias[0] = 2.0f;

    SensorModel sensor;
    sensor_model_init(&sensor, &config, 3);

    float total = 0.0f;
    int n = 4000;

    for (int i = 0; i < n; i++) {
        total += sensor_model_read_imu(&sensor, &quad, 0.001f).gyro_x;
    }

    /* Noise and vibration average out; the bias does not. */
    assert(nearly_equal(total / n, 2.0f, 0.1f));
}

static float accel_vibration_energy(float imbalance)
{
    QuadModel quad;
    hovering_quad(&quad);

    SensorConfig config = sensor_default_config();
    config.accel_noise_std = 0.0f;
    config.rotor_imbalance[1] = imbalance;

    SensorModel sensor;
    sensor_model_init(&sensor, &config, 5);

    float energy = 0.0f;

    for (int i = 0; i < 1000; i++) {
        ImuSample s = sensor_model_read_imu(&sensor, &quad, 0.001f);
        energy += s.accel_x * s.accel_x;
    }

    return energy;
}

static void test_damaged_prop_increases_vibration(void)
{
    float normal = accel_vibration_energy(1.0f);
    float damaged = accel_vibration_energy(4.0f);

    assert(damaged > 2.0f * normal);
}

static void test_barometer_is_noisy_but_unbiased(void)
{
    QuadModel quad;
    hovering_quad(&quad);

    SensorModel sensor;
    sensor_model_init(&sensor, 0, 11);

    float total = 0.0f;
    int n = 5000;

    for (int i = 0; i < n; i++) {
        total += sensor_model_read_altitude(&sensor, &quad);
    }

    assert(nearly_equal(total / n, 3.0f, 0.01f));
}

/*
 * With realistic noise, vibration and a calibrated-out gyro bias, the
 * unchanged attitude controller still levels the aircraft.
 */
static void test_controller_levels_with_realistic_sensor(void)
{
    QuadModel quad;
    quad_init(&quad, 0, 8.0f, 4.0f);
    quad.altitude = 5.0f;

    float hover = quad_hover_throttle(&quad.params);
    MotorOutputs start = { hover, hover, hover, hover };
    quad.motor_state = start;

    SensorConfig config = sensor_default_config();
    config.gyro_bias[0] = 1.5f;
    config.gyro_bias[1] = -0.8f;

    SensorModel sensor;
    sensor_model_init(&sensor, &config, 99);

    FlightController controller;
    flight_controller_init_3d(&controller, 8.0f, 4.0f, 1.5f, -0.8f, 0.0f);

    float dt = 0.001f;
    float worst_late_error = 0.0f;

    for (int i = 0; i < 4000; i++) {
        ImuSample s = sensor_model_read_imu(&sensor, &quad, dt);
        FlightControllerOutput out = flight_controller_update_3d(
            &controller, &s, 0.0f, 0.0f, 0.0f, hover, dt);
        quad_step(&quad, out.motors, dt);

        if (i > 3000) {
            float e = fmaxf(fabsf(quad.roll_angle), fabsf(quad.pitch_angle));
            worst_late_error = fmaxf(worst_late_error, e);
        }
    }

    assert(worst_late_error < 0.5f);
}

int main(void)
{
    test_ideal_sensor_matches_ideal_imu();
    test_same_seed_repeats_exactly();
    test_gaussian_has_unit_spread();
    test_gyro_bias_appears_in_average();
    test_damaged_prop_increases_vibration();
    test_barometer_is_noisy_but_unbiased();
    test_controller_levels_with_realistic_sensor();

    printf("All sensor model tests passed.\n");
    return 0;
}
