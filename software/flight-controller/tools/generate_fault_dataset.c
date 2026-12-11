/*
 * Writes a labelled CSV of fault-detection features from randomised
 * simulated flights.
 *
 *   generate_fault_dataset <flights per class> <first seed> > data.csv
 *
 * Each row is one 256-sample window. The flight column lets the
 * training script keep all windows from one flight on the same side of
 * the train/test split.
 */
#include <stdio.h>
#include <stdlib.h>

#include "fault_scenario.h"

static void write_row(
    void *context,
    const FaultScenario *s,
    int window_index,
    const float features[FAULT_FEATURE_COUNT]
)
{
    FILE *out = context;

    fprintf(out, "%u,%d,%d,%d,%.4f", s->seed, window_index,
            (int)s->fault, s->fault_motor, s->fault_severity);

    for (int i = 0; i < FAULT_FEATURE_COUNT; i++) {
        fprintf(out, ",%.7g", features[i]);
    }

    fputc('\n', out);
}

int main(int argc, char **argv)
{
    int flights_per_class = argc > 1 ? atoi(argv[1]) : 200;
    unsigned first_seed = argc > 2 ? (unsigned)strtoul(argv[2], 0, 10) : 1u;

    if (flights_per_class <= 0) {
        fprintf(stderr, "usage: %s <flights per class> [first seed]\n", argv[0]);
        return 1;
    }

    printf("flight,window,label,fault_motor,severity");

    for (int i = 0; i < FAULT_FEATURE_COUNT; i++) {
        printf(",%s", FAULT_FEATURE_NAMES[i]);
    }

    printf("\n");

    uint32_t seed = first_seed;

    for (int n = 0; n < flights_per_class; n++) {
        for (int c = 0; c < FAULT_CLASS_COUNT; c++) {
            FaultScenario s = fault_scenario_make(seed++, (FaultClass)c);
            fault_scenario_fly(&s, write_row, stdout);
        }
    }

    return 0;
}
