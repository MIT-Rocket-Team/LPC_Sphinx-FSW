#ifndef __CALIBRATE_MAGN_H__
#define __CALIBRATE_MAGN_H__

#include "algorithm.h"
#include "sphinx_data.h"
#include "states_config.h"

typedef struct { 
    double magn_max[3];
    double magn_min[3];
    double num_packets;
    double max_packets;
} MagnCalibrateContext;


typedef struct {
    MagnCalibrate* biases;
    MagnReadings* readings;
} MagnCalibrateParams;

void magn_calibrate_init(Algorithm* alg, MagnCalibrateParams* params); 

void magn_calibrate_start(Algorithm *self, PlatformRuntime *runtime); 
void magn_calibrate_loop(Algorithm *self, PlatformRuntime *runtime); 
void magn_calibrate_stop(Algorithm *self, PlatformRuntime *runtime); 

#endif