#include "altitude_controller.h"

#include <math.h>

#define DEG_TO_RAD (3.14159265358979323846f / 180.0f)

/* Limit tilt compensation to 60 degrees of combined bank. */
#define GRAVITY 9.81f

#define MIN_TILT_FACTOR 0.5f

/* Only integrate within this distance of the target. */
#define INTEGRAL_ZONE_M 1.0f

static float clamp(float value, float min, float max)
{
    if (value < min) {
        return min;
    }

    if (value > max) {
        return max;
    }

    return value;
}

void altitude_controller_init(
    AltitudeController *controller,
    float hover_throttle
)
{
    if (controller == 0) {
        return;
    }

    controller->kp = 0.35f;
    controller->ki = 0.1f;
    controller->kd = 0.2f;

    controller->hover_throttle = hover_throttle;
    controller->min_throttle = 0.1f;
    controller->max_throttle = 0.9f;
    controller->integral_limit = 0.15f;

    /*
     * Critically damped alpha-beta-gamma gains for alpha = 0.02:
     * beta = 2(2 - a) - 4·sqrt(1 - a), gamma = beta² / (2a).
     * Gains were chosen by sweeping the full simulated stack at 500 Hz
     * for overshoot, payload error and throttle noise.
     */
    controller->filter_alpha = 0.02f;
    controller->filter_beta = 0.000202f;
    controller->filter_gamma = 0.00000102f;

    controller->integral = 0.0f;
    controller->estimated_altitude = 0.0f;
    controller->estimated_velocity = 0.0f;
    controller->acceleration_correction = 0.0f;
    controller->last_vertical_throttle = hover_throttle;
    controller->has_estimate = 0;
}

void altitude_controller_reset(
    AltitudeController *controller,
    float current_altitude
)
{
    if (controller == 0) {
        return;
    }

    controller->integral = 0.0f;
    controller->estimated_altitude = current_altitude;
    controller->estimated_velocity = 0.0f;
    controller->acceleration_correction = 0.0f;
    controller->last_vertical_throttle = controller->hover_throttle;
    controller->has_estimate = 1;
}

static void update_estimate(
    AltitudeController *c,
    float measured_altitude,
    float dt
)
{
    if (!c->has_estimate) {
        altitude_controller_reset(c, measured_altitude);
        return;
    }

    /*
     * Predict using the thrust commanded last step: hover throttle
     * gives zero vertical acceleration, more throttle climbs. Using
     * the command removes most of the lag a plain alpha-beta filter
     * would add; the barometer then corrects any model error.
     */
    float predicted_acceleration = 0.0f;

    if (c->hover_throttle > 0.0f) {
        predicted_acceleration =
            GRAVITY * (c->last_vertical_throttle / c->hover_throttle - 1.0f);
    }

    c->estimated_velocity +=
        (predicted_acceleration + c->acceleration_correction) * dt;

    float predicted = c->estimated_altitude + c->estimated_velocity * dt;
    float residual = measured_altitude - predicted;

    c->estimated_altitude = predicted + c->filter_alpha * residual;
    c->estimated_velocity += (c->filter_beta / dt) * residual;

    /*
     * Third filter state: learns how wrong the thrust prediction is
     * (payload, battery sag, a wrong hover estimate), so the speed
     * estimate does not drift when the model is off.
     */
    c->acceleration_correction +=
        (2.0f * c->filter_gamma / (dt * dt)) * residual;
}

float altitude_controller_update(
    AltitudeController *controller,
    float target_altitude,
    float measured_altitude,
    float roll_deg,
    float pitch_deg,
    float dt
)
{
    if (controller == 0) {
        return 0.0f;
    }

    if (dt <= 0.0f) {
        return controller->hover_throttle;
    }

    update_estimate(controller, measured_altitude, dt);

    float error = target_altitude - controller->estimated_altitude;

    /*
     * Anti-windup: only integrate near the target, so a long climb
     * does not store up throttle that later causes overshoot, and
     * clamp the integral's total contribution.
     */
    if (controller->ki > 0.0f &&
        fabsf(error) < INTEGRAL_ZONE_M) {
        float limit = controller->integral_limit / controller->ki;
        controller->integral =
            clamp(controller->integral + error * dt, -limit, limit);
    }

    float correction =
        controller->kp * error +
        controller->ki * controller->integral -
        controller->kd * controller->estimated_velocity;

    float tilt =
        cosf(roll_deg * DEG_TO_RAD) * cosf(pitch_deg * DEG_TO_RAD);

    if (tilt < MIN_TILT_FACTOR) {
        tilt = MIN_TILT_FACTOR;
    }

    float throttle =
        (controller->hover_throttle + correction) / tilt;

    throttle = clamp(
        throttle,
        controller->min_throttle,
        controller->max_throttle
    );

    /* Vertical share of the thrust, for next step's prediction. */
    controller->last_vertical_throttle = throttle * tilt;

    return throttle;
}
