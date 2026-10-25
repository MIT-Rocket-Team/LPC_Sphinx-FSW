#ifndef __READ_ALT_H__
#define __READ_ALT_H__

#include "algorithm.h"
#include <stdbool.h>
#include "sphinx_data.h"

typedef struct { 
    double alpha; 
} AltLpfConfig;

typedef struct {
    double filtered;
    bool initialized;
} AltLpfState;

typedef struct {
    AltimeterReadings *baro; 
    AltimeterReadings *tof; 
} AltReadParams;

void alt_read_init(Algorithm* alg, AltReadParams* params, const AltLpfConfig* config, AltLpfState* state);

void alt_read_start(Algorithm *self, PlatformRuntime *runtime); 
void alt_read_loop(Algorithm *self, PlatformRuntime *runtime); 
void alt_read_stop(Algorithm *self, PlatformRuntime *runtime); 

#endif