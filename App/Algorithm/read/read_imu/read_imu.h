#ifndef __ALG_IMU_READ_H__
#define __ALG_IMU_READ_H__

#include "algorithm.h"
#include "sphinx_data.h"

typedef struct { 
    double accel_alpha; 
    double gyro_alpha;
} ImuLpfConfig;

typedef struct {
    double accel_filtered[3];
    double gyro_filtered[3];
    bool initialized;
} ImuLpfState;

typedef struct {
    ImuReadings* readings;         // written: raw + filtered accel/gyro
    const ImuCalibrate* biases;    // read-only here; written by calibrate_imu
} ImuReadParams;

void imu_read_init(Algorithm* alg, const ImuReadParams* params, const ImuLpfConfig* config, ImuLpfState* state);

void imu_read_start(Algorithm *self, PlatformRuntime *runtime); 
void imu_read_loop(Algorithm *self, PlatformRuntime *runtime); 
void imu_read_stop(Algorithm *self, PlatformRuntime *runtime); 

#endif