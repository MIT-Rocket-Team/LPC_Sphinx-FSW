#include "states_config.h"
#include "alg_altimeter_read.h"
#include "alg_magnetometer_read.h"
#include "alg_generic_pid_update.h"
#include "config.h"

// algorithms (may need to move to separate file)
Algorithm alg_altim_read; 
Algorithm alg_mag_read; 
Algorithm alg_some_pid; 
Algorithm alg_altimeter_pid; 

State idle_state = {
    .algorithms = {
        &alg_altim_read, 
        &alg_mag_read
    },
    .algorithm_count = 2, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_IDLE
};


State flight_state = {
    .algorithms = {
        &alg_altim_read, 
        &alg_mag_read
    },
    .algorithm_count = 2, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_FLIGHT
};

void state_setup(PlatformRuntime *runtime) {
    // init algorithms
    alt_read_init(&alg_altim_read); 
    mag_read_init(&alg_mag_read); 
    // TODO: this is just a mockup of how this will look like
    generic_pid_update_init(&alg_some_pid, NULL, NULL); 
    generic_pid_update_init(&alg_altimeter_pid, &altitude_controller_configs, NULL); 

    // more setup if we'd like (ie. global state)
}

State* state_check_for_transitions(PlatformRuntime *runtime, State *curState) {
    if (curState == NULL) return &idle_state; 
    // if (state_equal(curState, STATE_FLIGHT)) {}
    return NULL; 
}