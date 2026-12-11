#include "fault_scenario.h"

#include "altitude_controller.h"
#include "flight_controller.h"
#include "quad_model.h"
#include "sensor_model.h"

/* Time to take off and settle before features are recorded. */
#define SETTLE_TIME_S 3.0f

static float uniform(SensorModel *rng, float low, float high)
{
    return low + (high - low) * sensor_model_uniform(rng);
}

FaultScenario fault_scenario_make(uint32_t seed, FaultClass fault)
{
    SensorModel rng;
    sensor_model_init(&rng, 0, seed * 2654435761u + 1u);

    FaultScenario s = {
        .seed = seed,
        .fault = fault,
        .fault_motor = (int)(sensor_model_uniform(&rng) * 4.0f) & 3,
        .fault_severity = 0.0f,
        .duration_s = 10.0f
    };

    switch (fault) {
    case FAULT_DAMAGED_PROP:
        /* Vibration 2.5x to 6x a normal propeller. */
        s.fault_severity = uniform(&rng, 2.5f, 6.0f);
        break;
    case FAULT_WEAK_MOTOR:
        /* Motor delivers 70 % to 90 % of commanded thrust. */
        s.fault_severity = uniform(&rng, 0.7f, 0.9f);
        break;
    default:
        break;
    }

    return s;
}

int fault_scenario_fly(
    const FaultScenario *scenario,
    FaultWindowHandler handler,
    void *context
)
{
    if (scenario == 0 || handler == 0) {
        return -1;
    }

    /* A separate generator for scenario details keeps sensor noise independent. */
    SensorModel rng;
    sensor_model_init(&rng, 0, scenario->seed * 40503u + 7u);

    QuadParams params = quad_default_params();
    params.mass_kg = uniform(&rng, 0.9f, 1.15f);

    SensorConfig sensor_config = sensor_default_config();
    float noise_scale = uniform(&rng, 0.7f, 1.4f);
    sensor_config.gyro_noise_std *= noise_scale;
    sensor_config.accel_noise_std *= noise_scale;
    sensor_config.vibration_accel *= uniform(&rng, 0.7f, 1.3f);
    sensor_config.vibration_gyro *= uniform(&rng, 0.7f, 1.3f);

    /* Real propellers are never perfectly balanced. */
    for (int i = 0; i < 4; i++) {
        sensor_config.rotor_imbalance[i] = uniform(&rng, 0.6f, 1.6f);
    }

    float bias[3];

    for (int i = 0; i < 3; i++) {
        bias[i] = uniform(&rng, -1.0f, 1.0f);
        sensor_config.gyro_bias[i] = bias[i];
    }

    QuadModel quad;
    quad_init(&quad, &params, 0.0f, 0.0f);

    if (scenario->fault == FAULT_DAMAGED_PROP) {
        sensor_config.rotor_imbalance[scenario->fault_motor] =
            scenario->fault_severity;
    } else if (scenario->fault == FAULT_WEAK_MOTOR) {
        quad_set_motor_efficiency(
            &quad, scenario->fault_motor, scenario->fault_severity);
    }

    SensorModel sensor;
    sensor_model_init(&sensor, &sensor_config, scenario->seed + 1u);

    /*
     * Calibration on the ground is imperfect: the controller removes
     * most, but not all, of the gyro bias.
     */
    FlightController attitude;
    flight_controller_init_3d(
        &attitude, 0.0f, 0.0f,
        bias[0] + uniform(&rng, -0.1f, 0.1f),
        bias[1] + uniform(&rng, -0.1f, 0.1f),
        bias[2] + uniform(&rng, -0.1f, 0.1f));

    /* The controller assumes the nominal 1 kg aircraft. */
    QuadParams nominal = quad_default_params();
    AltitudeController altitude;
    altitude_controller_init(&altitude, quad_hover_throttle(&nominal));

    float target_altitude = uniform(&rng, 1.0f, 3.0f);

    float target_roll = 0.0f;
    float target_pitch = 0.0f;
    float target_yaw_rate = 0.0f;
    float next_stick_change = SETTLE_TIME_S;

    float dt = 1.0f / FAULT_SCENARIO_RATE_HZ;
    int steps = (int)(scenario->duration_s * FAULT_SCENARIO_RATE_HZ);

    FaultFeatureWindow window;
    fault_features_reset(&window);
    int window_index = 0;

    for (int i = 0; i < steps; i++) {
        float t = (float)i * dt;

        /* Pilot moves the sticks every 0.5 to 2 seconds. */
        if (t >= next_stick_change) {
            target_roll = uniform(&rng, -10.0f, 10.0f);
            target_pitch = uniform(&rng, -10.0f, 10.0f);
            target_yaw_rate = uniform(&rng, -30.0f, 30.0f);
            next_stick_change = t + uniform(&rng, 0.5f, 2.0f);
        }

        ImuSample imu = sensor_model_read_imu(&sensor, &quad, dt);
        float baro = sensor_model_read_altitude(&sensor, &quad);

        float throttle = altitude_controller_update(
            &altitude, target_altitude, baro,
            attitude.attitude.roll, attitude.attitude.pitch, dt);

        FlightControllerOutput out = flight_controller_update_3d(
            &attitude, &imu, target_roll, target_pitch,
            target_yaw_rate, throttle, dt);

        quad_step(&quad, out.motors, dt);

        if (t < SETTLE_TIME_S) {
            continue;
        }

        fault_features_add(&window, &imu, &out.motors);

        if (window.count == FAULT_SCENARIO_WINDOW) {
            float features[FAULT_FEATURE_COUNT];
            fault_features_compute(&window, features);
            handler(context, scenario, window_index++, features);
            fault_features_reset(&window);
        }
    }

    return window_index;
}
