#ifndef __KALMAN_MAGN_H__
#define __KALMAN_MAGN_H__
#include "algorithm.h"
#include "platform_runtime.h"
#include "sphinx_data.h"
#include "kalman_utils.h"
#include "quaternion.h"

typedef struct {
    const kalman_config* config;
    double r_N[3];
} KalmanMagnConfig;

void magn_update_init(Algorithm* alg, kalman_state* state, const KalmanMagnConfig* magn_config, MagnReadings* magn_readings); 

void magn_update_start(Algorithm *self, PlatformRuntime *runtime); 
void magn_update_loop(Algorithm *self, PlatformRuntime *runtime); 
void magn_update_stop(Algorithm *self, PlatformRuntime *runtime);

#endif