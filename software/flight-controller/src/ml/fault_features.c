#include "fault_features.h"

#include <math.h>
#include <string.h>

const char *const FAULT_FEATURE_NAMES[FAULT_FEATURE_COUNT] = {
    "accel_x_std", "accel_y_std", "accel_z_std",
    "gyro_x_std", "gyro_y_std", "gyro_z_std",
    "accel_x_hf", "accel_y_hf",
    "gyro_x_hf", "gyro_y_hf",
    "motor_fl_offset", "motor_fr_offset", "motor_rr_offset", "motor_rl_offset",
    "throttle_mean",
    "gyro_z_mean"
};

void fault_features_reset(FaultFeatureWindow *window)
{
    if (window != 0) {
        memset(window, 0, sizeof(*window));
    }
}

void fault_features_add(
    FaultFeatureWindow *window,
    const ImuSample *s,
    const MotorOutputs *m
)
{
    if (window == 0 || s == 0 || m == 0) {
        return;
    }

    if (window->count == 0) {
        window->reference = *s;
    }

    /*
     * Accumulate offsets from the window's first sample. Without this,
     * sum-of-squares minus squared-mean loses almost all precision in
     * float when the signal sits far from zero (accel_z is about 9.8
     * while its vibration is a few hundredths).
     */
    const ImuSample *r = &window->reference;
    float accel[3] = {
        s->accel_x - r->accel_x, s->accel_y - r->accel_y, s->accel_z - r->accel_z
    };
    float gyro[3] = {
        s->gyro_x - r->gyro_x, s->gyro_y - r->gyro_y, s->gyro_z - r->gyro_z
    };

    for (int i = 0; i < 3; i++) {
        window->accel_sum[i] += accel[i];
        window->accel_sum_sq[i] += accel[i] * accel[i];
        window->gyro_sum[i] += gyro[i];
        window->gyro_sum_sq[i] += gyro[i] * gyro[i];
    }

    if (window->count > 0) {
        const ImuSample *p = &window->previous;
        float dax = s->accel_x - p->accel_x;
        float day = s->accel_y - p->accel_y;
        float dgx = s->gyro_x - p->gyro_x;
        float dgy = s->gyro_y - p->gyro_y;

        window->accel_diff_sq[0] += dax * dax;
        window->accel_diff_sq[1] += day * day;
        window->gyro_diff_sq[0] += dgx * dgx;
        window->gyro_diff_sq[1] += dgy * dgy;
    }

    window->motor_sum[0] += m->front_left;
    window->motor_sum[1] += m->front_right;
    window->motor_sum[2] += m->rear_right;
    window->motor_sum[3] += m->rear_left;

    window->previous = *s;
    window->count++;
}

static float standard_deviation(float sum, float sum_sq, int n)
{
    float mean = sum / (float)n;
    float variance = sum_sq / (float)n - mean * mean;

    /* Rounding can make a constant signal's variance slightly negative. */
    return variance > 0.0f ? sqrtf(variance) : 0.0f;
}

int fault_features_compute(
    const FaultFeatureWindow *w,
    float f[FAULT_FEATURE_COUNT]
)
{
    if (w == 0 || f == 0 || w->count < 2) {
        return -1;
    }

    int n = w->count;
    float diffs = (float)(n - 1);

    for (int i = 0; i < 3; i++) {
        f[i] = standard_deviation(w->accel_sum[i], w->accel_sum_sq[i], n);
        f[3 + i] = standard_deviation(w->gyro_sum[i], w->gyro_sum_sq[i], n);
    }

    f[6] = sqrtf(w->accel_diff_sq[0] / diffs);
    f[7] = sqrtf(w->accel_diff_sq[1] / diffs);
    f[8] = sqrtf(w->gyro_diff_sq[0] / diffs);
    f[9] = sqrtf(w->gyro_diff_sq[1] / diffs);

    float motor_mean[4];
    float collective = 0.0f;

    for (int i = 0; i < 4; i++) {
        motor_mean[i] = w->motor_sum[i] / (float)n;
        collective += motor_mean[i];
    }

    collective /= 4.0f;

    for (int i = 0; i < 4; i++) {
        f[10 + i] = motor_mean[i] - collective;
    }

    f[14] = collective;
    f[15] = w->reference.gyro_z + w->gyro_sum[2] / (float)n;

    return 0;
}
