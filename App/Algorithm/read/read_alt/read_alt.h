#ifndef __READ_ALT_H__
#define __READ_ALT_H__

#include "algorithm.h"
#include <stdbool.h>
#include "sphinx_data.h"

typedef enum { TOF, BAROMETER } AltType;

typedef struct { 
    double alpha; 
    AltType alt_type;
} AltLpfConfig;

typedef struct {
    double filtered;
    bool initialized;
} AltLpfState;

typedef struct {
    AltimeterReadings* readings;   // written: raw + filtered altitude
    const AltCalibrate* biases;    // read-only here; written by calibrate_alt
} AltReadParams;

void alt_read_init(Algorithm* alg, const AltReadParams* params, const AltLpfConfig* config, AltLpfState* state);

void alt_read_start(Algorithm *self, PlatformRuntime *runtime); 
void alt_read_loop(Algorithm *self, PlatformRuntime *runtime); 
void alt_read_stop(Algorithm *self, PlatformRuntime *runtime); 

#endif