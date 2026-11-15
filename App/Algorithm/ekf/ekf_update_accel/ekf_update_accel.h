#ifndef __KALMAN_ACCEL_H__
#define __KALMAN_ACCEL_H__
#include "algorithm.h"
#include "kalman_utils.h"

// define struct to pass in control_output and system_characteristics to kalman accel 
typedef struct {
    const kalman_config *config;
    const system_characteristics *chars;
    const bool on_pad;
} KalmanAccelConfig;

void accel_update_init(Algorithm* alg, kalman_state* state, const KalmanAccelConfig* accel_config, control_output* controller_output); 


void accel_update_start(Algorithm *self, PlatformRuntime *runtime); 
void accel_update_loop(Algorithm *self, PlatformRuntime *runtime); 
void accel_update_stop(Algorithm *self, PlatformRuntime *runtime);


#endif