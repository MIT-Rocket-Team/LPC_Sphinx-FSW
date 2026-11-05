#ifndef __CALIBRATE_IMU_H__
#define __CALIBRATE_IMU_H__

#include "algorithm.h"
#include "sphinx_data.h"

typedef struct { 
    double magn_max[3];
    double magn_min[3];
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