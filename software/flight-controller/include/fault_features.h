#ifndef FAULT_FEATURES_H
#define FAULT_FEATURES_H

#include "imu.h"
#include "mixer.h"

/*
 * Turns a window of IMU samples and motor commands into a short feature
 * vector for the fault detector.
 *
 * Streaming: samples are added one at a time and only running sums are
 * kept, so the STM32 needs no sample buffer. The same code produces the
 * training data on the Mac, so the model sees identical features in
 * training and in flight.
 *
 * Features (FAULT_FEATURE_COUNT = 16):
 *   0-2   accelerometer x, y, z standard deviation        (m/s²)
 *   3-5   gyro x, y, z standard deviation                 (deg/s)
 *   6-7   accelerometer x, y high-frequency energy        (m/s² per sample, RMS)
 *   8-9   gyro x, y high-frequency energy                 (deg/s per sample, RMS)
 *   10-13 each motor's mean command minus the 4-motor mean
 *         (front left, front right, rear right, rear left)
 *   14    mean collective command
 *   15    mean gyro z                                     (deg/s)
 *
 * High-frequency energy is the RMS of sample-to-sample differences. It
 * responds to vibration at rotor frequency but hardly to pilot input.
 * Motor asymmetry shows a weak motor: the attitude loop hides the tilt
 * by commanding that motor harder.
 */

#define FAULT_FEATURE_COUNT 16

typedef struct {
    int count;

    float accel_sum[3];
    float accel_sum_sq[3];
    float gyro_sum[3];
    float gyro_sum_sq[3];

    float accel_diff_sq[2];
    float gyro_diff_sq[2];

    float motor_sum[4];

    ImuSample reference;
    ImuSample previous;
} FaultFeatureWindow;

void fault_features_reset(FaultFeatureWindow *window);

void fault_features_add(
    FaultFeatureWindow *window,
    const ImuSample *sample,
    const MotorOutputs *motors
);

/* Returns 0 and fills features once the window holds 2+ samples. */
int fault_features_compute(
    const FaultFeatureWindow *window,
    float features[FAULT_FEATURE_COUNT]
);

/* Names, for CSV headers and reports. */
extern const char *const FAULT_FEATURE_NAMES[FAULT_FEATURE_COUNT];

#endif
