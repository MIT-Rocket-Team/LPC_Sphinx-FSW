#ifndef __CALIBRATE_ALT_H__
#define __CALIBRATE_ALT_H__

#include "algorithm.h"
#include "sphinx_data.h"
#include "platform_runtime.h"
#include "sphinx_io.h"
#include "lpf.h"
#include "states_config.h"

typedef struct { 
    double alt_max;
    double alt_min;
    double max_packets; // TODO: DEFINEEEE
} AltCalibrateContext;

typedef struct {
    AltCalibrate* biases;
    AltimeterReadings* readings;
} AltCalibrateParams;

void alt_calibrate_init(Algorithm* alg, AltCalibrateParams* params, AltCalibrateContext* context); 

void alt_calibrate_start(Algorithm *self, PlatformRuntime *runtime); 
void alt_calibrate_loop(Algorithm *self, PlatformRuntime *runtime); 
void alt_calibrate_stop(Algorithm *self, PlatformRuntime *runtime); 

#endif