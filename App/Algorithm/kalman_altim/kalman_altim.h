#ifndef __KALMAN_ALTIM_H__
#define __KALMAN_ALTIM_H__
#include "kalman.h"

void add_altim_input(kalman_config* config, kalman_state* state, double altitude_meters); 

#endif