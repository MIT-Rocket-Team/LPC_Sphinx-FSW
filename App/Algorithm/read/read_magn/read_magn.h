#ifndef __READ_MAGN_H__
#define __READ_MAGN_H__

#include <stdbool.h>
#include "algorithm.h"
#include "sphinx_data.h"

typedef struct {
    double alpha;
} MagnLpfConfig;

typedef struct {
    double magn_filtered[3];
    bool initialized;
} MagnLpfState;

typedef struct {
    MagnReadings* readings;
    MagnCalibrate* biases;
} MagnReadParams;

void magn_read_init(Algorithm* alg, MagnReadParams* params, const MagnLpfConfig* config, MagnLpfState* state);

void magn_read_start(Algorithm *self, PlatformRuntime *runtime);
void magn_read_loop(Algorithm *self, PlatformRuntime *runtime);
void magn_read_stop(Algorithm *self, PlatformRuntime *runtime);

#endif