#ifndef ALTITUDE_CONTROLLER_H
#define ALTITUDE_CONTROLLER_H

/*
 * Altitude hold: turns a target altitude and a barometer reading into
 * the collective throttle that the Quad-X mixer expects.
 *
 *   barometer --> alpha-beta filter --> altitude + vertical speed
 *                                             |
 *   target ----> PI on altitude, D on speed --+--> hover + correction
 *                                                  ÷ cos(roll)·cos(pitch)
 *                                                  --> throttle 0..1
 *
 * - The alpha-beta filter smooths barometer noise and estimates
 *   vertical speed without differentiating the raw reading. Its
 *   prediction step uses the last throttle command, which removes most
 *   of the filter's lag.
 * - Damping acts on the estimated speed, not on the error, so a new
 *   target does not cause a derivative kick.
 * - The integral learns any difference between the assumed and the
 *   real hover throttle (extra payload, battery sag).
 * - Dividing by cos(roll)·cos(pitch) restores the lift lost when the
 *   aircraft banks. The divisor is limited so steep angles cannot
 *   demand runaway throttle.
 */

typedef struct {
    float kp;               /* throttle per metre of error */
    float ki;               /* throttle per metre·second */
    float kd;               /* throttle per m/s of vertical speed */

    float hover_throttle;   /* feed-forward, 0..1 */
    float min_throttle;
    float max_throttle;
    float integral_limit;   /* clamp on ki·integral, throttle units */

    float filter_alpha;     /* altitude correction gain, 0..1 */
    float filter_beta;      /* speed correction gain */
    float filter_gamma;     /* thrust-model correction gain */

    float integral;
    float estimated_altitude;
    float estimated_velocity;
    float acceleration_correction;
    float last_vertical_throttle;
    int has_estimate;
} AltitudeController;

void altitude_controller_init(
    AltitudeController *controller,
    float hover_throttle
);

void altitude_controller_reset(
    AltitudeController *controller,
    float current_altitude
);

/*
 * Returns collective throttle (0..1). Angles in degrees.
 */
float altitude_controller_update(
    AltitudeController *controller,
    float target_altitude,
    float measured_altitude,
    float roll_deg,
    float pitch_deg,
    float dt
);

#endif
