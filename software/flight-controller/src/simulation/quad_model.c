#include "quad_model.h"

#include <math.h>

#define GRAVITY 9.81f
#define PI_F 3.14159265358979323846f
#define DEG_TO_RAD (PI_F / 180.0f)
#define RAD_TO_DEG (180.0f / PI_F)
#define INV_SQRT2 0.70710678118654752f

static float clamp01(float value)
{
    if (value < 0.0f) {
        return 0.0f;
    }

    if (value > 1.0f) {
        return 1.0f;
    }

    return value;
}

QuadParams quad_default_params(void)
{
    QuadParams params = {
        .mass_kg = 1.0f,
        .arm_length_m = 0.11f,
        .inertia_xx = 0.008f,
        .inertia_yy = 0.008f,
        .inertia_zz = 0.014f,
        /* Matches SimulatedDrone: 0.5 command hovers a 1 kg aircraft. */
        .max_motor_thrust_n = 4.905f,
        .yaw_torque_per_newton = 0.016f,
        .motor_time_constant_s = 0.035f,
        .angular_drag = 0.002f,
        .linear_drag = 0.3f
    };

    return params;
}

void quad_init(
    QuadModel *quad,
    const QuadParams *params,
    float initial_roll_deg,
    float initial_pitch_deg
)
{
    if (quad == 0) {
        return;
    }

    QuadModel zero = { 0 };
    *quad = zero;

    quad->params =
        params != 0 ? *params : quad_default_params();

    quad->roll_angle = initial_roll_deg;
    quad->pitch_angle = initial_pitch_deg;

    quad->motor_efficiency.front_left = 1.0f;
    quad->motor_efficiency.front_right = 1.0f;
    quad->motor_efficiency.rear_right = 1.0f;
    quad->motor_efficiency.rear_left = 1.0f;
}

float quad_hover_throttle(const QuadParams *params)
{
    if (params == 0 || params->max_motor_thrust_n <= 0.0f) {
        return 0.0f;
    }

    return (params->mass_kg * GRAVITY) /
           (4.0f * params->max_motor_thrust_n);
}

void quad_set_motor_efficiency(
    QuadModel *quad,
    int motor_index,
    float efficiency
)
{
    if (quad == 0) {
        return;
    }

    efficiency = clamp01(efficiency);

    switch (motor_index) {
    case 0: quad->motor_efficiency.front_left = efficiency; break;
    case 1: quad->motor_efficiency.front_right = efficiency; break;
    case 2: quad->motor_efficiency.rear_right = efficiency; break;
    case 3: quad->motor_efficiency.rear_left = efficiency; break;
    default: break;
    }
}

static float motor_lag(float state, float command, float alpha)
{
    return state + alpha * (clamp01(command) - state);
}

float quad_total_thrust(const QuadModel *quad)
{
    if (quad == 0) {
        return 0.0f;
    }

    const MotorOutputs *m = &quad->motor_state;
    const MotorOutputs *e = &quad->motor_efficiency;

    return quad->params.max_motor_thrust_n * (
        m->front_left * e->front_left +
        m->front_right * e->front_right +
        m->rear_right * e->rear_right +
        m->rear_left * e->rear_left
    );
}

void quad_step(
    QuadModel *quad,
    MotorOutputs commands,
    float dt
)
{
    if (quad == 0 || dt <= 0.0f) {
        return;
    }

    const QuadParams *p = &quad->params;

    /*
     * Motors: first-order lag towards the command. This discrete form
     * stays stable for any dt.
     */
    float alpha = dt / (p->motor_time_constant_s + dt);

    quad->motor_state.front_left =
        motor_lag(quad->motor_state.front_left, commands.front_left, alpha);
    quad->motor_state.front_right =
        motor_lag(quad->motor_state.front_right, commands.front_right, alpha);
    quad->motor_state.rear_right =
        motor_lag(quad->motor_state.rear_right, commands.rear_right, alpha);
    quad->motor_state.rear_left =
        motor_lag(quad->motor_state.rear_left, commands.rear_left, alpha);

    float t_max = p->max_motor_thrust_n;
    float fl = quad->motor_state.front_left * quad->motor_efficiency.front_left * t_max;
    float fr = quad->motor_state.front_right * quad->motor_efficiency.front_right * t_max;
    float rr = quad->motor_state.rear_right * quad->motor_efficiency.rear_right * t_max;
    float rl = quad->motor_state.rear_left * quad->motor_efficiency.rear_left * t_max;

    /*
     * Torques. In an X frame each motor sits arm/sqrt(2) from both the
     * roll and the pitch axis.
     */
    float moment_arm = p->arm_length_m * INV_SQRT2;

    float roll_torque = moment_arm * ((fl + rl) - (fr + rr));
    float pitch_torque = moment_arm * ((rl + rr) - (fl + fr));
    float yaw_torque = p->yaw_torque_per_newton * ((fr + rl) - (fl + rr));

    float roll_rate_rad = quad->roll_rate * DEG_TO_RAD;
    float pitch_rate_rad = quad->pitch_rate * DEG_TO_RAD;
    float yaw_rate_rad = quad->yaw_rate * DEG_TO_RAD;

    quad->roll_acceleration =
        (roll_torque - p->angular_drag * roll_rate_rad) /
        p->inertia_xx * RAD_TO_DEG;
    quad->pitch_acceleration =
        (pitch_torque - p->angular_drag * pitch_rate_rad) /
        p->inertia_yy * RAD_TO_DEG;
    quad->yaw_acceleration =
        (yaw_torque - p->angular_drag * yaw_rate_rad) /
        p->inertia_zz * RAD_TO_DEG;

    /* Semi-implicit Euler: update rates first, then angles. */
    quad->roll_rate += quad->roll_acceleration * dt;
    quad->pitch_rate += quad->pitch_acceleration * dt;
    quad->yaw_rate += quad->yaw_acceleration * dt;

    quad->roll_angle += quad->roll_rate * dt;
    quad->pitch_angle += quad->pitch_rate * dt;
    quad->yaw_angle += quad->yaw_rate * dt;

    /*
     * Translation. The thrust vector tilts with the airframe, so only
     * cos(roll)·cos(pitch) of it lifts the aircraft. The rest pushes it
     * sideways: positive roll (right side down) moves right (+y) and
     * positive pitch (nose down) moves forward (+x).
     */
    float roll_rad = quad->roll_angle * DEG_TO_RAD;
    float pitch_rad = quad->pitch_angle * DEG_TO_RAD;
    float thrust = fl + fr + rr + rl;

    float ax = (thrust * sinf(pitch_rad) * cosf(roll_rad) -
                p->linear_drag * quad->vx) / p->mass_kg;
    float ay = (thrust * sinf(roll_rad) -
                p->linear_drag * quad->vy) / p->mass_kg;
    float az = (thrust * cosf(roll_rad) * cosf(pitch_rad) -
                p->linear_drag * quad->vertical_velocity) / p->mass_kg -
               GRAVITY;

    quad->vx += ax * dt;
    quad->vy += ay * dt;
    quad->vertical_velocity += az * dt;

    quad->x += quad->vx * dt;
    quad->y += quad->vy * dt;
    quad->altitude += quad->vertical_velocity * dt;

    /* Ground contact. */
    if (quad->altitude <= 0.0f) {
        quad->altitude = 0.0f;

        if (quad->vertical_velocity < 0.0f) {
            quad->vertical_velocity = 0.0f;
        }

        quad->vx = 0.0f;
        quad->vy = 0.0f;
    }
}
