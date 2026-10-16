#include "states_config.h"
#include "alg_altimeter_read.h"
#include "alg_generic_pid_update.h"
#include "config.h"
#include "ekf_update_gps.h"
#include "sphinx_data.h"
#include "ekf_update_accel.h"
#include "ekf_update_magn.h"
#include "ekf_predict.h"


// algorithms (may need to move to separate file)
Algorithm alg_altim_read; 
Algorithm alg_some_pid; 
Algorithm alg_altimeter_pid; 
Algorithm alg_kalman_accel; 
Algorithm alg_kalman_gps;
Algorithm alg_kalman_magn;
Algorithm ekf_predict;

kalman_state ekf_state;
EkfPredictParams ekf_predict_params; 

State idle_state = {
    .algorithms = {
        &alg_altim_read,
        &alg_kalman_accel,
        &alg_kalman_gps,
        &alg_kalman_magn,
        &ekf_predict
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
        &alg_kalman_magn
    },
    .algorithm_count = 4, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_FLIGHT
};

void state_setup(PlatformRuntime *runtime) {
    // init algorithms
    alt_read_init(&alg_altim_read); 

    // Init Kalman filter
    init_kalman_state(&ekf_state, sphinx_data.state_est);
    for (int i = 0; i < 9; i++) ekf_state.covariance[i * 9 + i] = kalman_initial_cov_diag[i];
    // Init Kalman accel, gps read alg
    accel_read_init(&alg_kalman_accel, &ekf_state, &kalman_accel_config, sphinx_data.controller_output); // Note: PID needs to be implemented
    gps_read_init(&alg_kalman_gps, &ekf_state, &kalman_gps_config, sphinx_data.gps_readings);
    magn_read_init(&alg_kalman_magn, &ekf_state, &kalman_magn_config, sphinx_data.magn_readings);
    ekf_predict_init(&ekf_predict, &ekf_state, &ekf_predict_config, &ekf_predict_params);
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