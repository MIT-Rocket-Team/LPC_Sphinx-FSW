#include "states_config.h"
#include "read_alt.h"
#include "read_imu.h"
#include "alg_generic_pid_update.h"
#include "config.h"
#include "ekf_update_gps.h"
#include "sphinx_data.h"
#include "ekf_update_accel.h"
#include "ekf_update_magn.h"
#include "ekf_update_alt.h"
#include "ekf_predict.h"


// algorithms (may need to move to separate file)
Algorithm alg_read_alt;
Algorithm alg_read_imu;
Algorithm alg_read_gps;
Algorithm alg_read_magn;
Algorithm alg_some_pid;
Algorithm alg_altimeter_pid;
Algorithm alg_ekf_update_accel;
Algorithm alg_ekf_update_gps;
Algorithm alg_ekf_update_magn;
Algorithm alg_ekf_update_alt;
Algorithm alg_ekf_predict;

kalman_state ekf_state;
EkfPredictParams ekf_predict_params;
AltReadParams alt_read_params;
AltLpfState alt_lpf_state;
ImuLpfState imu_lpf_state;

State idle_state = {
    // ONLY READ ON IDLE STATE
    .algorithms = {
        &alg_read_alt
    },
    .algorithm_count = 1, 
    .alg_enabled = 0xFFF, 
    .state_id = STATE_IDLE
};


State flight_state = {
    .algorithms = {
        // SENSOR READS FIRST
        &alg_read_alt,
        &alg_read_imu,
        &alg_read_magn,
        &alg_read_gps,

        // PREDICT BEFORE UPDATE
        &alg_ekf_predict,

        // UPDATES
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_alt
    },
    .algorithm_count = 9, 
    .alg_enabled = 0xFFF, 
    .state_id = STATE_FLIGHT
};

void state_setup(PlatformRuntime *runtime) {
    // init read algorithms
    alt_lpf_state = (AltLpfState){0};
    imu_lpf_state = (ImuLpfState){0};
    alt_read_params.baro = sphinx_data.baro_readings;
    alt_read_params.tof  = sphinx_data.tof_readings;
    alt_read_init(&alg_read_alt, &alt_read_params,  &alt_lpf_config, &alt_lpf_state);
    imu_read_init(&alg_read_imu, sphinx_data.imu_readings, &imu_lpf_config, &imu_lpf_state);

    // Init Kalman filter
    init_kalman_state(&ekf_state, sphinx_data.state_est);

    // set parameters for ekf
    ekf_predict_params.imu_readings = sphinx_data.imu_readings;
    ekf_predict_params.controller_output = sphinx_data.controller_output;

    for (int i = 0; i < 9; i++) ekf_state.covariance[i * 9 + i] = kalman_initial_cov_diag[i];
    // init predict
    ekf_predict_init(&alg_ekf_predict,&ekf_state, &ekf_predict_config, &ekf_predict_params);

    // init pid
    // TODO: this is just a mockup of how this will look like
    generic_pid_update_init(&alg_some_pid, NULL, NULL); 
    generic_pid_update_init(&alg_altimeter_pid, &altitude_controller_configs, NULL); 

    // init update algs
    accel_update_init(&alg_ekf_update_accel, &ekf_state, &kalman_accel_config, sphinx_data.controller_output); // Note: PID needs to be implemented
    gps_update_init(&alg_ekf_update_gps, &ekf_state, &kalman_gps_config, sphinx_data.gps_readings);
    magn_update_init(&alg_ekf_update_magn, &ekf_state, &kalman_magn_config, sphinx_data.magn_readings);
    alt_update_init(&alg_ekf_update_alt,&ekf_state, &kalman_altim_config, sphinx_data.baro_readings);  

    // more setup if we'd like (ie. global state)
}

State* state_check_for_transitions(PlatformRuntime *runtime, State *curState) {
    if (curState == NULL) return &idle_state; 
    // if (state_equal(curState, STATE_FLIGHT)) {}
    return NULL; 
}