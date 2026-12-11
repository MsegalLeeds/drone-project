#ifndef SENSOR_MODEL_H
#define SENSOR_MODEL_H

#include <stdint.h>

#include "imu.h"
#include "quad_model.h"

/*
 * Imperfect IMU and barometer readings generated from a QuadModel.
 *
 * Adds, on top of the ideal imu_simulate_attitude_3d() reading:
 * - constant gyro and accelerometer bias
 * - white noise (Gaussian)
 * - vibration from each rotor at its own spin frequency, growing with
 *   the square of motor speed, as a real unbalanced rotor does
 * - an imbalance factor per rotor, for injecting a damaged propeller
 *
 * The random generator is seeded, so a given seed always reproduces the
 * same run. That keeps tests and generated datasets repeatable.
 *
 * The accelerometer still assumes no translational acceleration, like
 * imu_simulate_attitude_3d(). That is the same assumption the
 * complementary filter makes.
 */

typedef struct {
    float gyro_noise_std;    /* deg/s */
    float accel_noise_std;   /* m/s² */

    float gyro_bias[3];      /* deg/s, x y z */
    float accel_bias[3];     /* m/s², x y z */

    /* Rotor frequency at command 0 and command 1, Hz. */
    float rotor_idle_hz;
    float rotor_max_hz;

    /* Vibration of a balanced rotor at full speed. */
    float vibration_accel;   /* m/s² */
    float vibration_gyro;    /* deg/s */

    /* 1.0 = balanced. 4.0 = four times normal vibration (damaged prop). */
    float rotor_imbalance[4];

    float baro_noise_std;    /* m */
} SensorConfig;

typedef struct {
    SensorConfig config;
    uint32_t rng_state;
    float rotor_phase[4];
} SensorModel;

/* Typical values for an LSM6DSO on a small soft-mounted quad. */
SensorConfig sensor_default_config(void);

/* An ideal sensor: no noise, bias or vibration. */
SensorConfig sensor_ideal_config(void);

void sensor_model_init(
    SensorModel *sensor,
    const SensorConfig *config,
    uint32_t seed
);

/*
 * Read the IMU. dt is the time since the previous reading; it advances
 * the rotor phases.
 */
ImuSample sensor_model_read_imu(
    SensorModel *sensor,
    const QuadModel *quad,
    float dt
);

/* Barometric altitude, metres. */
float sensor_model_read_altitude(
    SensorModel *sensor,
    const QuadModel *quad
);

/* Gaussian random number, mean 0, standard deviation 1. */
float sensor_model_gaussian(SensorModel *sensor);

/* Uniform random number in [0, 1). */
float sensor_model_uniform(SensorModel *sensor);

#endif
