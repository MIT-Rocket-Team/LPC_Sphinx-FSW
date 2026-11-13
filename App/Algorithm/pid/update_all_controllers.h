#ifndef UPDATE_ALL_CONTROLLERS_H
#define UPDATE_ALL_CONTROLLERS_H

#include "state.h"
#include "sphinx_data.h"
#include "config.h"
#include <stdio.h>


typedef struct {
    PID_state* state_pid_alt;
    PID_state* state_pid_y_tilt;
    PID_state* state_pid_z_tilt;
    PID_state* state_pid_roll;
} PID_UpdateAll_Params;

// Interface initialization for state machine dispatch
void update_all_controllers_init(Algorithm *alg, PID_UpdateAll_Params* params);

// Loop callback executed every control cycle
void update_all_controllers_loop(Algorithm *self, PlatformRuntime *runtime);

#endif // ALG_UPDATE_ALL_CONTROLLERS_H
