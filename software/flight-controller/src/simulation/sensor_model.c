#include "sensor_model.h"

#include <math.h>

#define TWO_PI 6.28318530717958647692f

SensorConfig sensor_ideal_config(void)
{
    SensorConfig config = { 0 };

    config.rotor_idle_hz = 0.0f;
    config.rotor_max_hz = 0.0f;

    for (int i = 0; i < 4; i++) {
        config.rotor_imbalance[i] = 1.0f;
    }

    return config;
}

SensorConfig sensor_default_config(void)
{
    SensorConfig config = sensor_ideal_config();

    /*
     * Noise densities from the LSM6DSO datasheet are a few mdps/√Hz
     * and ~70 µg/√Hz; airframe vibration dominates in practice, so these
     * values are deliberately larger than the datasheet figures.
     */
    config.gyro_noise_std = 0.3f;
    config.accel_noise_std = 0.05f;

    /*
     * 2204 motor on 3S with a 5-inch prop: roughly 50 Hz at idle and
     * a few hundred Hz near full throttle.
     */
    config.rotor_idle_hz = 50.0f;
    config.rotor_max_hz = 400.0f;

    config.vibration_accel = 0.8f;
    config.vibration_gyro = 1.5f;

    config.baro_noise_std = 0.1f;

    return config;
}

void sensor_model_init(
    SensorModel *sensor,
    const SensorConfig *config,
    uint32_t seed
)
{
    if (sensor == 0) {
        return;
    }

    sensor->config =
        config != 0 ? *config : sensor_default_config();

    /* xorshift32 must never hold zero. */
    sensor->rng_state = seed != 0 ? seed : 0x9E3779B9u;

    for (int i = 0; i < 4; i++) {
        /* Rotors start at different angles. */
        sensor->rotor_phase[i] = TWO_PI * (float)i / 4.0f;
    }
}

static uint32_t next_random(SensorModel *sensor)
{
    uint32_t x = sensor->rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    sensor->rng_state = x;
    return x;
}

float sensor_model_uniform(SensorModel *sensor)
{
    /* 24 random bits give an exact float in [0, 1). */
    return (float)(next_random(sensor) >> 8) / 16777216.0f;
}

float sensor_model_gaussian(SensorModel *sensor)
{
    /* Box-Muller transform. */
    float u1 = sensor_model_uniform(sensor);
    float u2 = sensor_model_uniform(sensor);

    if (u1 < 1e-7f) {
        u1 = 1e-7f;
    }

    return sqrtf(-2.0f * logf(u1)) * cosf(TWO_PI * u2);
}

static float motor_command(const MotorOutputs *m, int index)
{
    switch (index) {
    case 0: return m->front_left;
    case 1: return m->front_right;
    case 2: return m->rear_right;
    default: return m->rear_left;
    }
}

ImuSample sensor_model_read_imu(
    SensorModel *sensor,
    const QuadModel *quad,
    float dt
)
{
    ImuSample sample = imu_simulate_attitude_3d(
        quad->roll_angle,
        quad->pitch_angle,
        quad->roll_rate,
        quad->pitch_rate,
        quad->yaw_rate
    );

    const SensorConfig *c = &sensor->config;

    /*
     * Rotor vibration. Each rotor adds a force rotating in the
     * airframe plane at its spin frequency. The force scales with
     * speed squared, like centrifugal force from an off-centre mass.
     * Corners sit on opposite sides of the roll and pitch axes, so
     * each one also shakes the gyros with its own sign.
     */
    static const float roll_side[4] = { 1.0f, -1.0f, -1.0f, 1.0f };
    static const float pitch_side[4] = { -1.0f, -1.0f, 1.0f, 1.0f };

    for (int i = 0; i < 4; i++) {
        float speed = motor_command(&quad->motor_state, i);
        float hz = c->rotor_idle_hz +
                   (c->rotor_max_hz - c->rotor_idle_hz) * speed;

        sensor->rotor_phase[i] += TWO_PI * hz * dt;

        if (sensor->rotor_phase[i] > TWO_PI) {
            sensor->rotor_phase[i] =
                fmodf(sensor->rotor_phase[i], TWO_PI);
        }

        float strength = c->rotor_imbalance[i] * speed * speed;
        float s = sinf(sensor->rotor_phase[i]);
        float co = cosf(sensor->rotor_phase[i]);

        sample.accel_x += c->vibration_accel * strength * s;
        sample.accel_y += c->vibration_accel * strength * co;
        sample.accel_z += 0.3f * c->vibration_accel * strength * s;

        sample.gyro_x += c->vibration_gyro * strength * roll_side[i] * co;
        sample.gyro_y += c->vibration_gyro * strength * pitch_side[i] * s;
        sample.gyro_z += 0.2f * c->vibration_gyro * strength * co;
    }

    sample.gyro_x += c->gyro_bias[0] + c->gyro_noise_std * sensor_model_gaussian(sensor);
    sample.gyro_y += c->gyro_bias[1] + c->gyro_noise_std * sensor_model_gaussian(sensor);
    sample.gyro_z += c->gyro_bias[2] + c->gyro_noise_std * sensor_model_gaussian(sensor);

    sample.accel_x += c->accel_bias[0] + c->accel_noise_std * sensor_model_gaussian(sensor);
    sample.accel_y += c->accel_bias[1] + c->accel_noise_std * sensor_model_gaussian(sensor);
    sample.accel_z += c->accel_bias[2] + c->accel_noise_std * sensor_model_gaussian(sensor);

    return sample;
}

float sensor_model_read_altitude(
    SensorModel *sensor,
    const QuadModel *quad
)
{
    return quad->altitude +
           sensor->config.baro_noise_std * sensor_model_gaussian(sensor);
}
