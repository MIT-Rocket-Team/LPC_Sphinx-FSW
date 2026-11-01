#ifndef __CALIBRATE_IMU_H__
#define __CALIBRATE_IMU_H__

#include "algorithm.h"
#include "sphinx_data.h"
#include "states_config.h"

typedef struct { 
    double gravity;  // Gravity is +9.81
    double max_packets; // TODO: update
} ImuCalibrateConfig;

typedef struct { 
    double accel_total[3];
    double gyro_total[3];
    double num_packets;
} ImuCalibrateContext;


typedef struct {
    ImuCalibrate* biases;
    ImuReadings* readings;
} ImuCalibrateParams;

void imu_calibrate_init(Algorithm* alg, ImuCalibrateParams* params, const ImuCalibrateConfig* config, ImuCalibrateContext* context); 

void imu_calibrate_start(Algorithm *self, PlatformRuntime *runtime); 
void imu_calibrate_loop(Algorithm *self, PlatformRuntime *runtime); 
void imu_calibrate_stop(Algorithm *self, PlatformRuntime *runtime); 

#endif