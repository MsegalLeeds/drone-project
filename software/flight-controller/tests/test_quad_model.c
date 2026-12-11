#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "flight_controller.h"
#include "imu.h"
#include "quad_model.h"

#define DT 0.001f

static int nearly_equal(float a, float b, float tolerance)
{
    return fabsf(a - b) < tolerance;
}

static MotorOutputs all_motors(float value)
{
    MotorOutputs m = { value, value, value, value };
    return m;
}

static void run(QuadModel *quad, MotorOutputs commands, float seconds)
{
    int steps = (int)(seconds / DT);

    for (int i = 0; i < steps; i++) {
        quad_step(quad, commands, DT);
    }
}

static void test_hover_throttle_matches_weight(void)
{
    QuadParams p = quad_default_params();

    float hover = quad_hover_throttle(&p);

    assert(nearly_equal(
        4.0f * hover * p.max_motor_thrust_n,
        p.mass_kg * 9.81f,
        0.001f));
}

static void test_level_hover_holds_altitude(void)
{
    QuadModel quad;
    quad_init(&quad, 0, 0.0f, 0.0f);
    quad.altitude = 2.0f;

    /* Let the motors spin up first; they start at zero thrust. */
    quad.motor_state = all_motors(quad_hover_throttle(&quad.params));

    run(&quad, all_motors(quad_hover_throttle(&quad.params)), 2.0f);

    assert(nearly_equal(quad.altitude, 2.0f, 0.001f));
    assert(nearly_equal(quad.roll_angle, 0.0f, 0.001f));
    assert(nearly_equal(quad.pitch_angle, 0.0f, 0.001f));
}

static void test_motors_do_not_respond_instantly(void)
{
    QuadModel quad;
    quad_init(&quad, 0, 0.0f, 0.0f);

    quad_step(&quad, all_motors(1.0f), DT);

    /* One millisecond into a 35 ms time constant: well short of full. */
    assert(quad.motor_state.front_left > 0.0f);
    assert(quad.motor_state.front_left < 0.1f);

    /* After five time constants the motor is essentially there. */
    run(&quad, all_motors(1.0f), 5.0f * quad.params.motor_time_constant_s);
    assert(quad.motor_state.front_left > 0.99f);
}

static void test_tilted_hover_loses_lift(void)
{
    QuadModel level;
    QuadModel tilted;

    quad_init(&level, 0, 0.0f, 0.0f);
    quad_init(&tilted, 0, 30.0f, 0.0f);

    level.altitude = tilted.altitude = 10.0f;

    float hover = quad_hover_throttle(&level.params);
    level.motor_state = tilted.motor_state = all_motors(hover);

    /* Hold the angle fixed so only the thrust direction matters. */
    for (int i = 0; i < 500; i++) {
        quad_step(&level, all_motors(hover), DT);
        quad_step(&tilted, all_motors(hover), DT);
        tilted.roll_angle = 30.0f;
        tilted.roll_rate = 0.0f;
    }

    assert(nearly_equal(level.altitude, 10.0f, 0.001f));
    assert(tilted.altitude < level.altitude);

    /* Right side down drifts right. */
    assert(tilted.vy > 0.0f);
}

static void test_roll_pitch_yaw_signs_match_mixer(void)
{
    QuadParams p = quad_default_params();
    float hover = quad_hover_throttle(&p);

    QuadModel quad;

    quad_init(&quad, 0, 0.0f, 0.0f);
    quad.altitude = 5.0f;
    run(&quad, mixer_quad_x(hover, 0.05f, 0.0f, 0.0f), 0.1f);
    assert(quad.roll_rate > 0.0f);

    quad_init(&quad, 0, 0.0f, 0.0f);
    quad.altitude = 5.0f;
    run(&quad, mixer_quad_x(hover, 0.0f, 0.05f, 0.0f), 0.1f);
    assert(quad.pitch_rate > 0.0f);

    quad_init(&quad, 0, 0.0f, 0.0f);
    quad.altitude = 5.0f;
    run(&quad, mixer_quad_x(hover, 0.0f, 0.0f, 0.05f), 0.1f);
    assert(quad.yaw_rate > 0.0f);
}

static void test_degraded_motor_produces_less_thrust(void)
{
    QuadModel healthy;
    QuadModel degraded;

    quad_init(&healthy, 0, 0.0f, 0.0f);
    quad_init(&degraded, 0, 0.0f, 0.0f);
    quad_set_motor_efficiency(&degraded, 0, 0.8f);

    healthy.altitude = degraded.altitude = 5.0f;

    run(&healthy, all_motors(0.5f), 0.5f);
    run(&degraded, all_motors(0.5f), 0.5f);

    assert(quad_total_thrust(&degraded) < quad_total_thrust(&healthy));

    /* Weak front-left motor: that corner drops. */
    assert(degraded.roll_angle < 0.0f);
    assert(degraded.pitch_angle > 0.0f);
}

static void test_ground_stops_fall(void)
{
    QuadModel quad;
    quad_init(&quad, 0, 0.0f, 0.0f);
    quad.altitude = 0.5f;

    run(&quad, all_motors(0.0f), 2.0f);

    assert(nearly_equal(quad.altitude, 0.0f, 1e-6f));
    assert(quad.vertical_velocity >= 0.0f);
}

static void test_zero_dt_does_not_change_state(void)
{
    QuadModel quad;
    quad_init(&quad, 0, 5.0f, -3.0f);

    quad_step(&quad, all_motors(1.0f), 0.0f);

    assert(quad.roll_angle == 5.0f);
    assert(quad.pitch_angle == -3.0f);
    assert(quad.motor_state.front_left == 0.0f);
}

/*
 * The existing attitude controller, unchanged, must still level the
 * aircraft when the plant has motor lag and real inertia.
 */
static void test_existing_controller_levels_quad_model(void)
{
    QuadModel quad;
    quad_init(&quad, 0, 10.0f, -5.0f);
    quad.altitude = 5.0f;

    FlightController controller;
    flight_controller_init_3d(&controller, 10.0f, -5.0f, 0.0f, 0.0f, 0.0f);

    float hover = quad_hover_throttle(&quad.params);
    quad.motor_state = all_motors(hover);

    float control_dt = 0.002f; /* 500 Hz loop */

    for (int i = 0; i < 1500; i++) {
        ImuSample sample = imu_simulate_attitude_3d(
            quad.roll_angle, quad.pitch_angle,
            quad.roll_rate, quad.pitch_rate, quad.yaw_rate);

        FlightControllerOutput out = flight_controller_update_3d(
            &controller, &sample, 0.0f, 0.0f, 0.0f, hover, control_dt);

        quad_step(&quad, out.motors, control_dt);
    }

    assert(nearly_equal(quad.roll_angle, 0.0f, 0.1f));
    assert(nearly_equal(quad.pitch_angle, 0.0f, 0.1f));
    assert(nearly_equal(quad.yaw_rate, 0.0f, 0.1f));

    /* Without altitude control, lift lost while tilted is never regained. */
    assert(quad.altitude < 5.0f);
}

int main(void)
{
    test_hover_throttle_matches_weight();
    test_level_hover_holds_altitude();
    test_motors_do_not_respond_instantly();
    test_tilted_hover_loses_lift();
    test_roll_pitch_yaw_signs_match_mixer();
    test_degraded_motor_produces_less_thrust();
    test_ground_stops_fall();
    test_zero_dt_does_not_change_state();
    test_existing_controller_levels_quad_model();

    printf("All quad model tests passed.\n");
    return 0;
}
