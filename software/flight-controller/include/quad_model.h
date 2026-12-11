#ifndef QUAD_MODEL_H
#define QUAD_MODEL_H

#include "mixer.h"

/*
 * Higher-fidelity quadcopter model for control and ML development.
 *
 * Compared with SimulatedDrone this adds:
 * - physical units (kg, m, kg·m², N)
 * - first-order motor response (motors cannot change thrust instantly)
 * - per-motor thrust efficiency, for injecting a degraded motor
 * - thrust tilted with the airframe, so vertical lift falls as it banks
 * - horizontal motion produced by the tilted thrust
 * - simple linear aerodynamic drag
 *
 * Sign conventions match SimulatedDrone, the mixer and the attitude
 * estimator:
 * - more thrust on the left  -> positive roll
 * - more thrust at the rear  -> positive pitch
 * - more thrust on CW motors -> positive yaw rate
 *
 * Angles are in degrees and rates in degrees/second, like the rest of
 * the project. Altitude is positive upward.
 *
 * Limitations: Euler-angle dynamics with no gyroscopic coupling, no
 * ground effect, no battery sag and no blade-flapping. Treat the
 * results as a development tool, not a substitute for rig tests.
 */

typedef struct {
    float mass_kg;
    float arm_length_m;          /* motor centre to airframe centre */
    float inertia_xx;            /* roll  inertia, kg·m² */
    float inertia_yy;            /* pitch inertia, kg·m² */
    float inertia_zz;            /* yaw   inertia, kg·m² */
    float max_motor_thrust_n;    /* thrust of one motor at command 1.0 */
    float yaw_torque_per_newton; /* reaction torque per newton of thrust, m */
    float motor_time_constant_s; /* first-order motor lag */
    float angular_drag;          /* N·m per rad/s */
    float linear_drag;           /* N per m/s */
} QuadParams;

typedef struct {
    QuadParams params;

    float roll_angle;
    float pitch_angle;
    float yaw_angle;

    float roll_rate;
    float pitch_rate;
    float yaw_rate;

    /* World frame, metres. z is altitude, positive upward. */
    float x;
    float y;
    float altitude;

    float vx;
    float vy;
    float vertical_velocity;

    /* Thrust each motor is actually producing, 0..1 of maximum. */
    MotorOutputs motor_state;

    /* 1.0 = healthy. 0.8 = motor gives 80 % of commanded thrust. */
    MotorOutputs motor_efficiency;

    /* Last-step accelerations, kept for sensor simulation. */
    float roll_acceleration;
    float pitch_acceleration;
    float yaw_acceleration;
} QuadModel;

/*
 * Parameters loosely based on the planned build: about 1 kg take-off
 * mass, 2204 motors, Quad-X frame. Replace with measured values once
 * the rig tests are done.
 */
QuadParams quad_default_params(void);

void quad_init(
    QuadModel *quad,
    const QuadParams *params,
    float initial_roll_deg,
    float initial_pitch_deg
);

/*
 * Motor command (0..1) that holds a level hover for these parameters.
 */
float quad_hover_throttle(const QuadParams *params);

/*
 * Set one motor's efficiency. motor_index: 0 front left, 1 front right,
 * 2 rear right, 3 rear left (same order as MotorOutputs).
 */
void quad_set_motor_efficiency(
    QuadModel *quad,
    int motor_index,
    float efficiency
);

/*
 * Advance the model by dt seconds. Ground contact: altitude cannot go
 * below zero, and the model rests on the ground until thrust exceeds
 * weight.
 */
void quad_step(
    QuadModel *quad,
    MotorOutputs commands,
    float dt
);

/* Total thrust currently produced by all four motors, newtons. */
float quad_total_thrust(const QuadModel *quad);

#endif
