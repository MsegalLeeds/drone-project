#ifndef FAULT_SCENARIO_H
#define FAULT_SCENARIO_H

#include <stdint.h>

#include "fault_detector.h"
#include "fault_features.h"

/*
 * One randomised simulated flight, used to generate labelled training
 * data and to test the detector end to end.
 *
 * Every flight differs in mass, natural propeller imbalance, sensor
 * noise, gyro bias, hover height and pilot stick input, so the model
 * cannot learn one particular aircraft. A faulty flight additionally has
 * one damaged propeller (extra vibration) or one weak motor (less
 * thrust) on a random corner.
 *
 * The full stack runs at 1 kHz: sensor model -> attitude and altitude
 * controllers -> mixer -> quad model. Feature windows start once the
 * aircraft has taken off and settled.
 */

#define FAULT_SCENARIO_RATE_HZ 1000
#define FAULT_SCENARIO_WINDOW 256

typedef struct {
    uint32_t seed;
    FaultClass fault;
    int fault_motor;           /* 0..3, MotorOutputs order */
    float fault_severity;      /* imbalance factor, or efficiency loss */
    float duration_s;
} FaultScenario;

/* Builds a scenario whose details all come from the seed. */
FaultScenario fault_scenario_make(uint32_t seed, FaultClass fault);

typedef void (*FaultWindowHandler)(
    void *context,
    const FaultScenario *scenario,
    int window_index,
    const float features[FAULT_FEATURE_COUNT]
);

/* Flies the scenario, calling handler once per completed window. */
int fault_scenario_fly(
    const FaultScenario *scenario,
    FaultWindowHandler handler,
    void *context
);

#endif
