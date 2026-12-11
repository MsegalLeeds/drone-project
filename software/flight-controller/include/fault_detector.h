#ifndef FAULT_DETECTOR_H
#define FAULT_DETECTOR_H

#include "fault_features.h"

/*
 * Small neural network that classifies a feature window as:
 *   0 healthy, 1 damaged propeller, 2 weak motor.
 *
 * The weights come from software/ml/train_fault_model.py, which writes
 * src/ml/fault_model_weights.h. Inference is plain C with no dynamic
 * memory: standardise -> dense + ReLU -> dense -> softmax.
 *
 * The detector is advisory. It must never command the motors; its
 * output is for logging, warnings and the failsafe logic to consider.
 */

typedef enum {
    FAULT_HEALTHY = 0,
    FAULT_DAMAGED_PROP = 1,
    FAULT_WEAK_MOTOR = 2,
    FAULT_CLASS_COUNT = 3
} FaultClass;

typedef struct {
    FaultClass predicted;
    float probability[FAULT_CLASS_COUNT];
} FaultPrediction;

FaultPrediction fault_detector_predict(
    const float features[FAULT_FEATURE_COUNT]
);

const char *fault_class_name(FaultClass fault);

#endif
