#ifndef __KALMAN_MAGN_H__
#define __KALMAN_MAGN_H__
#include <kalman.h>


void add_magn_input(kalman_config* config, kalman_state* state, double* r_N, int16_t* magn_new); 


#endif