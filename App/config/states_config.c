#include "states_config.h"
#include "read_alt.h"
#include "read_imu.h"
#include "read_gps.h"
#include "read_magn.h"
#include "alg_generic_pid_update.h"
#include "config.h"
#include "ekf_update_gps.h"
#include "sphinx_data.h"
#include "ekf_update_accel.h"
#include "ekf_update_magn.h"
#include "ekf_update_alt.h"
#include "ekf_predict.h"
#include "tvc_moment_to_beta.h"
#include "tvc_steering.h"
#include "thrust_scaling.h"

// algorithms (may need to move to separate file)
// Calibrate
Algorithm alg_calibrate_imu;
Algorithm alg_calibrate_magn;
Algorithm alg_calibrate_baro;
Algorithm alg_calibrate_tof;

Algorithm alg_read_tof;
Algorithm alg_read_baro;
Algorithm alg_read_imu;
Algorithm alg_read_gps;
Algorithm alg_read_magn;
Algorithm alg_some_pid;
Algorithm alg_baro_pid;
Algorithm alg_tof_pid;

Algorithm alg_ekf_update_accel;
Algorithm alg_ekf_update_gps;
Algorithm alg_ekf_update_magn;
Algorithm alg_ekf_update_baro;
Algorithm alg_ekf_update_tof;
Algorithm alg_ekf_predict;

Algorithm alg_prop_steering;
Algorithm alg_tvc_steering;
Algorithm alg_tvc_moment_to_beta;
Algorithm alg_thrust_scaling;

//structs
ImuCalibrate imu_biases;
MagnCalibrate magn_biases;
AltCalibrate baro_biases;
AltCalibrate tof_biases;

kalman_state ekf_state;
EkfPredictParams ekf_predict_params;
AltReadParams baro_read_params;
AltReadParams tof_read_params;
ImuReadParams imu_read_params;
MagnReadParams magn_read_params;
AltLpfState baro_lpf_state;
AltLpfState tof_lpf_state;
ImuLpfState imu_lpf_state;
GpsLpfState gps_lpf_state;
MagnLpfState magn_lpf_state;

TVCMomentToBetaParams tvc_moment_to_beta_params;
ThrustScalingParams thurst_scaling_params;
TvcSteeringConfig tvc_config;
system_characteristics prop_config;

// PRE FLIGHT STATES

State idle_state = {
    // ONLY READ ON IDLE STATE
    .algorithms = {
        // TODO: add radio algs

    },
    .algorithm_count = 0, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_IDLE
};

State startup_state = {
    .algorithms = {
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
    },
    .algorithm_count = 5, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_STARTUP
};

State imu_calibration_state = {
    .algorithms = {
        &alg_calibrate_imu,
        &alg_read_imu
    },
    .algorithm_count = 2, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_IMU_CALIBRATION
};

State magn_calibration_state = {
    .algorithms = {
        &alg_calibrate_magn,
        &alg_read_magn,
    },
    .algorithm_count = 2, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_MAGN_CALIBRATION
};

State baro_calibration_state = {
    .algorithms = {
        &alg_calibrate_baro,
        &alg_read_baro,
    },
    .algorithm_count = 2, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_BARO_CALIBRATION
};

State tof_calibration_state = {
    .algorithms = {
        &alg_read_tof,
        &alg_calibrate_tof,
    },
    .algorithm_count = 2, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_TOF_CALIBRATION
};

// OFF NOMINAL STATES
State abort_state = {
    .algorithms = {
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
    },
    .algorithm_count = 5, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_ABORT
};

State emergency_landing_state = {
    .algorithms = {
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
    },
    .algorithm_count = 5, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_EMERGENCY_LANDING
};

// FLIGHT STATE
State flight_state = {
    .algorithms = {
        // SENSOR READS FIRST
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_imu,
        &alg_read_magn,
        &alg_read_gps,

        // PREDICT BEFORE UPDATE
        &alg_ekf_predict,

        // UPDATES
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro
    },
    .algorithm_count = 11, 
    .alg_enabled = 0xFF, 
    .state_id = STATE_FLIGHT
};

void state_setup(PlatformRuntime *runtime) {
    // init read algorithms
    baro_lpf_state = (AltLpfState){0};
    tof_lpf_state = (AltLpfState){0};
    imu_lpf_state = (ImuLpfState){0};
    gps_lpf_state = (GpsLpfState){0};
    magn_lpf_state = (MagnLpfState){0};

    baro_read_params = (AltReadParams){ .readings = sphinx_data.baro_readings, .biases = &baro_biases };
    tof_read_params  = (AltReadParams){ .readings = sphinx_data.tof_readings,  .biases = &tof_biases };
    imu_read_params  = (ImuReadParams){ .readings = sphinx_data.imu_readings,  .biases = &imu_biases };
    magn_read_params = (MagnReadParams){ .readings = sphinx_data.magn_readings, .biases = &magn_biases };

    // TODO: update values
    prop_config = (system_characteristics) {.c = 0, .kt =0, .ktheta = 0, .m = 0};
    tvc_config = (TvcSteeringConfig) {.y_angle = 0, .y_servo = 0, .z_angle=0, .z_servo=0};

    alt_read_init(&alg_read_tof,  &tof_read_params,  &tof_lpf_config,  &tof_lpf_state);
    alt_read_init(&alg_read_baro, &baro_read_params, &baro_lpf_config, &baro_lpf_state);
    imu_read_init(&alg_read_imu,  &imu_read_params,  &imu_lpf_config,  &imu_lpf_state);
    gps_read_init(&alg_read_gps, sphinx_data.gps_readings, &gps_lpf_config, &gps_lpf_state);
    magn_read_init(&alg_read_magn, &magn_read_params, &magn_lpf_config, &magn_lpf_state);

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

    // init update algs
    accel_update_init(&alg_ekf_update_accel, &ekf_state, &kalman_accel_config, sphinx_data.controller_output); // Note: PID needs to be implemented
    gps_update_init(&alg_ekf_update_gps, &ekf_state, &kalman_gps_config, sphinx_data.gps_readings);
    magn_update_init(&alg_ekf_update_magn, &ekf_state, &kalman_magn_config, sphinx_data.magn_readings);
    alt_update_init(&alg_ekf_update_baro,&ekf_state, &kalman_altim_config, sphinx_data.baro_readings);  
    alt_update_init(&alg_ekf_update_tof,&ekf_state, &kalman_altim_config, sphinx_data.tof_readings);  

    // init actuator algs
    prop_steering_init(&alg_prop_steering, &prop_config, sphinx_data.controller_output);
    tvc_steering_init(&alg_tvc_steering, &tvc_config, sphinx_data.controller_output);
    // tvc_moment_to_beta_init(&alg_tvc_moment_to_beta, &tvc_moment_to_beta_params);
    // alg_thrust_scaling_init(&alg_thrust_scaling, &, sphinx_data.controller_output)
    

    // more setup if we'd like (ie. global state)
}

State* state_check_for_transitions(PlatformRuntime *runtime, State *curState) {
    if (curState == NULL) return &idle_state; 
    // if (state_equal(curState, STATE_FLIGHT)) {}
    return NULL; 
}