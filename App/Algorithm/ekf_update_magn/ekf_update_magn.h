#ifndef __KALMAN_MAGN_H__
#define __KALMAN_MAGN_H__
#include "algorithm.h"
#include "platform_runtime.h"
#include "kalman.h"
#include "sphinx_data.h"

typedef struct {
    const kalman_config* config;
    double r_N[3];
} KalmanMagnConfig;

void magn_read_init(Algorithm* alg, kalman_state* state, const KalmanMagnConfig* magn_config, MagnReadings* magn_readings); 

void magn_read_start(Algorithm *self, PlatformRuntime *runtime); 
void magn_read_loop(Algorithm *self, PlatformRuntime *runtime); 
void magn_read_stop(Algorithm *self, PlatformRuntime *runtime);

#endif