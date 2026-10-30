#include "states_config.h"
#include <alg_altimeter_read.h>
#include <alg_generic_pid_update.h>
#include <config.h>
#include <kalman_accel.h>
#include <sphinx_data.h>
#include <kalman_gps.h>
#include <alg_health_check.h>
#include <alg_radio_send.h>


// algorithms (may need to move to separate file)
Algorithm alg_altim_read; 
Algorithm alg_some_pid; 
Algorithm alg_altimeter_pid; 
Algorithm alg_kalman_accel; 
Algorithm alg_kalman_gps;
Algorithm alg_board_health_check;
Algorithm alg_radio_send;

kalman_state ekf_state;


State idle_state = {
    .algorithms = {
        &alg_altim_read,
        &alg_kalman_accel,
        &alg_kalman_gps,
        &alg_board_health_check,
        &alg_radio_send
    },
    .algorithm_count = 5, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_IDLE
};


State flight_state = {
    .algorithms = {
        &alg_altim_read,
        &alg_kalman_accel,
        &alg_kalman_gps,
        &alg_board_health_check,
        &alg_radio_send
    },
    .algorithm_count = 5, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_FLIGHT
};

void state_setup(PlatformRuntime *runtime) {
    // init algorithms
    alt_read_init(&alg_altim_read); 
    health_check_init(&alg_board_health_check);
    radio_send_init(&alg_radio_send);

    // Init Kalman filter
    init_kalman_state(&ekf_state, sphinx_data.state_est);
    for (int i = 0; i < 9; i++) ekf_state.covariance[i * 9 + i] = kalman_initial_cov_diag[i];
    // Init Kalman accel, gps read alg
    accel_read_init(&alg_kalman_accel, &ekf_state, &kalman_accel_config, sphinx_data.controller_output); // Note: PID needs to be implemented
    gps_read_init(&alg_kalman_gps, &ekf_state, &kalman_gps_config, sphinx_data.gps_readings);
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