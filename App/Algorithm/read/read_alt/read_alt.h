#ifndef __READ_ALT_H__
#define __READ_ALT_H__

#include "algorithm.h"
#include <stdbool.h>
#include "sphinx_data.h"

typedef struct { 
    double alpha; 
    bool type; // barometer == true, tof == false
} AltLpfConfig;

typedef struct {
    double filtered;
    bool initialized;
} AltLpfState;

void alt_read_init(Algorithm* alg, AltimeterReadings* params, const AltLpfConfig* config, AltLpfState* state);

void alt_read_start(Algorithm *self, PlatformRuntime *runtime); 
void alt_read_loop(Algorithm *self, PlatformRuntime *runtime); 
void alt_read_stop(Algorithm *self, PlatformRuntime *runtime); 

#endif