#ifndef __KALMAN_H__
#define __KALMAN_H__

#include "drivers.h"
#include "sphinx_data.h"
#include <string.h>


#define GRAVITY_ACCEL 9.81


typedef struct {
    VehicleState* cur_state; 
    double covariance[9*9]; 
} kalman_state; 

typedef struct {
    double process_noise_cov[9*9]; 
    
    double accel_cov[3*3];
    double magn_cov[3*3]; 
    double gps_cov[2*2]; 
    double altim_cov[1*1]; 
} kalman_config; 

void init_kalman_state(kalman_state* state_to_init, VehicleState* system_state);

void step_kalman_predict(kalman_config* config, kalman_state* state, struct control_output* controller_output, struct system_characteristics* chars, const double* omega_k, double dt);

#endif