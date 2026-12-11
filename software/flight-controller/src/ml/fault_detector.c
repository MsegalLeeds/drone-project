#include "fault_detector.h"

#include <math.h>

#include "fault_model_weights.h"

#if FAULT_MODEL_INPUTS != FAULT_FEATURE_COUNT
#error "fault_model_weights.h was trained on a different feature set"
#endif

_Static_assert(FAULT_MODEL_OUTPUTS == FAULT_CLASS_COUNT,
               "fault_model_weights.h was trained on a different set of classes");

FaultPrediction fault_detector_predict(
    const float features[FAULT_FEATURE_COUNT]
)
{
    float input[FAULT_MODEL_INPUTS];
    float hidden[FAULT_MODEL_HIDDEN];
    float logits[FAULT_MODEL_OUTPUTS];

    for (int i = 0; i < FAULT_MODEL_INPUTS; i++) {
        input[i] = (features[i] - FAULT_MODEL_MEAN[i]) / FAULT_MODEL_SCALE[i];
    }

    for (int h = 0; h < FAULT_MODEL_HIDDEN; h++) {
        float sum = FAULT_MODEL_B1[h];

        for (int i = 0; i < FAULT_MODEL_INPUTS; i++) {
            sum += FAULT_MODEL_W1[i][h] * input[i];
        }

        hidden[h] = sum > 0.0f ? sum : 0.0f;
    }

    float largest = -INFINITY;

    for (int o = 0; o < FAULT_MODEL_OUTPUTS; o++) {
        float sum = FAULT_MODEL_B2[o];

        for (int h = 0; h < FAULT_MODEL_HIDDEN; h++) {
            sum += FAULT_MODEL_W2[h][o] * hidden[h];
        }

        logits[o] = sum;

        if (sum > largest) {
            largest = sum;
        }
    }

    /* Softmax, shifted by the largest logit to avoid overflow. */
    FaultPrediction result = { FAULT_HEALTHY, { 0 } };
    float total = 0.0f;

    for (int o = 0; o < FAULT_MODEL_OUTPUTS; o++) {
        result.probability[o] = expf(logits[o] - largest);
        total += result.probability[o];
    }

    for (int o = 0; o < FAULT_MODEL_OUTPUTS; o++) {
        result.probability[o] /= total;

        if (result.probability[o] > result.probability[result.predicted]) {
            result.predicted = (FaultClass)o;
        }
    }

    return result;
}

const char *fault_class_name(FaultClass fault)
{
    switch (fault) {
    case FAULT_HEALTHY: return "healthy";
    case FAULT_DAMAGED_PROP: return "damaged_prop";
    case FAULT_WEAK_MOTOR: return "weak_motor";
    default: return "unknown";
    }
}
