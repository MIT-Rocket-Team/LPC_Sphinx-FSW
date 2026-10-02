#ifndef __ESTIMATOR_H__
#define __ESTIMATOR_H__

#include <stdint.h>

typedef struct {
    double bmp_alpha; 
    double gyro_alpha; 
    double attitude_alpha; 
} LPF_config; 

typedef struct {
    double bmp_lpf; 
    double gyro_lpf_rad_s[3]; 
    double attitude_lpf[4]; 
} LPF_state; 

void init_lpf_state(LPF_state* state);

void bmp_update(LPF_config* config, LPF_state* state, double bmp_new); 
void gyro_update(LPF_config* config, LPF_state* state, int32_t* gyro_new_rad_s);
void attitude_update(LPF_config* config, LPF_state* state, double* attitude_new);


#endif