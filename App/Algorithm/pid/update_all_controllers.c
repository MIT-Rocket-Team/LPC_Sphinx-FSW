#include "update_all_controllers.h"
#include "states_config.h"
#include "sphinx_data.h"
#include "config.h"
#include <stdio.h>

// Extern references to computed PID outputs
extern PID_state state_pid_alt;
extern PID_state state_pid_y_tilt;
extern PID_state state_pid_z_tilt;
extern PID_state state_pid_roll;

// External function prototype for hardware output computation
extern void compute_control_output(
    struct system_characteristics* chars,
    struct control_output* output,
    double beta_y_rad,
    double beta_z_rad,
    double thrust,
    double moment
);

void update_all_controllers_loop(Algorithm *self, PlatformRuntime *runtime) {
    (void)self;
    (void)runtime;

    // 1. Gather outputs from PID states in RAM
    double thrust     = state_pid_alt.prevOutput;
    double beta_y_rad = state_pid_y_tilt.prevOutput;
    double beta_z_rad = state_pid_z_tilt.prevOutput;
    double moment     = state_pid_roll.prevOutput;

    // 2. Dispatch mapped motor PWM and servo tilt commands
    if (sphinx_data.controller_output != NULL) {
        compute_control_output(
            (struct system_characteristics*)&vehicle_chars,
            (struct control_output*)sphinx_data.controller_output,
            beta_y_rad,
            beta_z_rad,
            thrust,
            moment
        );
    }
}

void update_all_controllers_init(Algorithm *alg) {
    if (!alg) return;
    alg->start = NULL;
    alg->loop  = update_all_controllers_loop;
    alg->stop  = NULL;
    alg->thread_idx = 1;
}
