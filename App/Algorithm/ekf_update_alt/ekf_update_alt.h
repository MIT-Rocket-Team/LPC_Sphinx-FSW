#ifndef __KALMAN_ALTIM_H__
#define __KALMAN_ALTIM_H__
#include "algorithm.h"
#include "kalman.h"
#include "sphinx_data.h"

// define struct to pass in control_output and system_characteristics to kalman altim 
typedef struct {
    const kalman_config *config;
    // const struct system_characteristics *chars; 
    // const AltimeterReadings readings;
} KalmanAltimConfig;

void altim_read_init(Algorithm* alg, kalman_state* state, const KalmanAltimConfig* altim_config, AltimeterReadings* altim_readings); 

void altim_read_start(Algorithm *self, PlatformRuntime *runtime); 
void altim_read_loop(Algorithm *self, PlatformRuntime *runtime); 
void altim_read_stop(Algorithm *self, PlatformRuntime *runtime);


#endif