#ifndef __ALG_GENERIC_PID_UPDATE_H__
#define __ALG_GENERIC_PID_UPDATE_H__


#include "algorithm.h"

typedef struct {
    // TODO: @ethanlai fill out
} GenericPIDParams; 


void generic_pid_update_init(Algorithm* alg, GenericPIDParams* params); 

void generic_pid_update_start(Algorithm *self, PlatformRuntime *runtime); 
void generic_pid_update_loop(Algorithm *self, PlatformRuntime *runtime); 
void generic_pid_update_stop(Algorithm *self, PlatformRuntime *runtime); 


#endif