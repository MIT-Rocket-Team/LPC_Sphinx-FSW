#ifndef __KALMAN_ACCEL_H__
#define __KALMAN_ACCEL_H__
#include "kalman.h"


void add_accel_input(kalman_config* config, kalman_state* state, struct control_output* controller_output, struct system_characteristics* chars, int32_t* accel_lsm_new);


#endif