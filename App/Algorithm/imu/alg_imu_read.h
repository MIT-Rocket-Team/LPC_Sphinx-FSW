#ifndef __ALG_IMU_READ_H__
#define __ALG_IMU_READ_H__

#include "algorithm.h"
#include "sphinx_data.h"

void imu_read_init(Algorithm* alg, ImuReadings* imu_readings); 

void imu_read_start(Algorithm *self, PlatformRuntime *runtime); 
void imu_read_loop(Algorithm *self, PlatformRuntime *runtime); 
void imu_read_stop(Algorithm *self, PlatformRuntime *runtime); 

#endif