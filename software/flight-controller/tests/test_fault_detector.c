#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <time.h>

#include "fault_detector.h"
#include "fault_features.h"
#include "fault_scenario.h"

/* Generated alongside the weights; holds the Python reference outputs. */
#include "../src/ml/fault_model_weights.h"

static int nearly_equal(float a, float b, float tolerance)
{
    return fabsf(a - b) < tolerance;
}

static void test_too_few_samples_is_rejected(void)
{
    FaultFeatureWindow w;
    fault_features_reset(&w);

    float f[FAULT_FEATURE_COUNT];
    assert(fault_features_compute(&w, f) != 0);

    ImuSample s = { 0 };
    MotorOutputs m = { 0.5f, 0.5f, 0.5f, 0.5f };
    fault_features_add(&w, &s, &m);
    assert(fault_features_compute(&w, f) != 0);
}

static void test_constant_signal_has_no_spread(void)
{
    FaultFeatureWindow w;
    fault_features_reset(&w);

    ImuSample s = { 1.0f, -2.0f, 3.0f, 0.1f, 0.2f, 9.81f };
    MotorOutputs m = { 0.5f, 0.5f, 0.5f, 0.5f };

    for (int i = 0; i < 100; i++) {
        fault_features_add(&w, &s, &m);
    }

    float f[FAULT_FEATURE_COUNT];
    assert(fault_features_compute(&w, f) == 0);

    for (int i = 0; i < 10; i++) {
        assert(nearly_equal(f[i], 0.0f, 1e-3f));
    }

    assert(nearly_equal(f[14], 0.5f, 1e-6f));
    assert(nearly_equal(f[15], 3.0f, 1e-5f));
}

static void test_alternating_signal_is_high_frequency(void)
{
    FaultFeatureWindow w;
    fault_features_reset(&w);
    MotorOutputs m = { 0.5f, 0.5f, 0.5f, 0.5f };

    /* +1, -1, +1 ... every sample: std 1, sample-to-sample change 2. */
    for (int i = 0; i < 100; i++) {
        ImuSample s = { 0 };
        s.accel_x = (i % 2 == 0) ? 1.0f : -1.0f;
        fault_features_add(&w, &s, &m);
    }

    float f[FAULT_FEATURE_COUNT];
    fault_features_compute(&w, f);

    assert(nearly_equal(f[0], 1.0f, 1e-4f));
    assert(nearly_equal(f[6], 2.0f, 1e-4f));
}

static void test_motor_offsets_show_the_working_motor(void)
{
    FaultFeatureWindow w;
    fault_features_reset(&w);

    ImuSample s = { 0 };
    MotorOutputs m = { 0.5f, 0.5f, 0.6f, 0.5f }; /* rear right works harder */

    for (int i = 0; i < 10; i++) {
        fault_features_add(&w, &s, &m);
    }

    float f[FAULT_FEATURE_COUNT];
    fault_features_compute(&w, f);

    assert(f[12] > 0.0f);
    assert(f[10] < 0.0f && f[11] < 0.0f && f[13] < 0.0f);
    assert(nearly_equal(f[10] + f[11] + f[12] + f[13], 0.0f, 1e-6f));
}

/* The C network must give the same answer as the Python one. */
static void test_matches_python_reference(void)
{
    for (int v = 0; v < FAULT_MODEL_TEST_VECTORS; v++) {
        FaultPrediction p = fault_detector_predict(FAULT_MODEL_TEST_INPUTS[v]);

        float total = 0.0f;

        for (int c = 0; c < FAULT_CLASS_COUNT; c++) {
            assert(nearly_equal(p.probability[c], FAULT_MODEL_TEST_OUTPUTS[v][c], 1e-4f));
            total += p.probability[c];
        }

        assert(nearly_equal(total, 1.0f, 1e-5f));
    }
}

typedef struct {
    int votes[FAULT_CLASS_COUNT];
} VoteCounter;

static void count_vote(
    void *context,
    const FaultScenario *scenario,
    int window_index,
    const float features[FAULT_FEATURE_COUNT]
)
{
    (void)scenario;
    (void)window_index;

    VoteCounter *counter = context;
    counter->votes[fault_detector_predict(features).predicted]++;
}

/*
 * Fly brand-new simulated flights (seeds far from the training and test
 * sets) through the whole stack and check the detector's majority vote.
 */
static void test_end_to_end_on_unseen_flights(void)
{
    int correct = 0;
    int total = 0;

    for (int c = 0; c < FAULT_CLASS_COUNT; c++) {
        for (int k = 0; k < 5; k++) {
            FaultScenario s = fault_scenario_make(900000u + 10u * (uint32_t)k + (uint32_t)c,
                                                  (FaultClass)c);
            VoteCounter counter = { { 0 } };

            int windows = fault_scenario_fly(&s, count_vote, &counter);
            assert(windows > 20);

            int best = 0;

            for (int i = 1; i < FAULT_CLASS_COUNT; i++) {
                if (counter.votes[i] > counter.votes[best]) {
                    best = i;
                }
            }

            correct += (best == c);
            total++;
        }
    }

    printf("End-to-end: %d of %d unseen flights classified correctly.\n", correct, total);
    assert(correct >= total - 2);
}

static void report_inference_cost(void)
{
    float features[FAULT_FEATURE_COUNT];

    for (int i = 0; i < FAULT_FEATURE_COUNT; i++) {
        features[i] = FAULT_MODEL_TEST_INPUTS[0][i];
    }

    int runs = 200000;
    volatile int sink = 0;
    clock_t start = clock();

    for (int i = 0; i < runs; i++) {
        features[0] += 1e-9f;
        sink += fault_detector_predict(features).predicted;
    }

    double seconds = (double)(clock() - start) / CLOCKS_PER_SEC;
    printf("Inference on this computer: %.2f us per window.\n", 1e6 * seconds / runs);
    (void)sink;
}

int main(void)
{
    test_too_few_samples_is_rejected();
    test_constant_signal_has_no_spread();
    test_alternating_signal_is_high_frequency();
    test_motor_offsets_show_the_working_motor();
    test_matches_python_reference();
    test_end_to_end_on_unseen_flights();
    report_inference_cost();

    printf("All fault detector tests passed.\n");
    return 0;
}
