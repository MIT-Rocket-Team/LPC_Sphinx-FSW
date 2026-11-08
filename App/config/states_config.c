#include "states_config.h"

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

Algorithm alg_propellor_one;
Algorithm alg_propellor_two;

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

// FLIGHT STATES
State ascent = {
    .algorithms = {
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

        // TODO: add qauternion algs
        //&compute_quat_err, 
        //&compute_pos_err_ascent
        
        // TODO: add pid algorithms
        //&y_pos_control,
        //&z_pos_control,
        //&y_tilt_control,
        //&z_tilt_control,
        //&altitude_control_ascent,
        //&roll_control,
        
        //actuator algs
        &alg_prop_steering,
        &alg_tvc_steering,
        &alg_tvc_moment_to_beta,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=10,
    .alg_enabled = 0xFF, 
    .state_id = STATE_ASCENT
};

State hover = {
    .algorithms = {
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

        // TODO: add qauternion algs
        //&compute_quat_err, 
        //&compute_pos_err_hover
        
        // TODO: add pid algorithms
        //&y_pos_control,
        //&z_pos_control,
        //&y_tilt_control,
        //&z_tilt_control,
        //&altitude_control_hover,
        //&roll_control,
        
        //actuator algs
        &alg_prop_steering,
        &alg_tvc_steering,
        &alg_tvc_moment_to_beta,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=10,
    .alg_enabled = 0xFF, 
    .state_id = STATE_HOVER
};

State primary_descent = {
    .algorithms = {
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

        // TODO: add qauternion algs
        //&compute_quat_err, 
        //&compute_pos_err_primary_descent
        
        // TODO: add pid algorithms
        //&y_pos_control,
        //&z_pos_control,
        //&y_tilt_control,
        //&z_tilt_control,
        //&altitude_control_primary_descent,
        //&roll_control,
        
        //actuator algs
        &alg_prop_steering,
        &alg_tvc_steering,
        &alg_tvc_moment_to_beta,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=10,
    .alg_enabled = 0xFF, 
    .state_id = STATE_PRIMARY_DESCENT
};

State terminal_descent = {
    .algorithms = {
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

        // TODO: add qauternion algs
        //&compute_quat_err, 
        //&compute_pos_err_terminal_descent,
        
        // TODO: add pid algorithms
        //&y_pos_control,
        //&z_pos_control,
        //&y_tilt_control,
        //&z_tilt_control,
        //&altitude_control_terminal_descent,
        //&roll_control,
        
        //actuator algs
        &alg_prop_steering,
        &alg_tvc_steering,
        &alg_tvc_moment_to_beta,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=10,
    .alg_enabled = 0xFF, 
    .state_id = STATE_TERMINAL_DESCENT
};

State landing = {
    .algorithms = {
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

        // TODO: add qauternion algs
        //&compute_quat_err, 
        //&compute_pos_err_landing,
        
        // TODO: add pid algorithms
        //&y_pos_control,
        //&z_pos_control,
        //&y_tilt_control,
        //&z_tilt_control,
        //&altitude_control_landing,
        //&roll_control,
        
        //actuator algs
        &alg_prop_steering,
        &alg_tvc_steering,
        &alg_tvc_moment_to_beta,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=10,
    .alg_enabled = 0xFF, 
    .state_id = STATE_LANDING
};

State system_safe = {
    .algorithms = {
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

    }, 
    .algorithm_count=6,
    .alg_enabled = 0xFF, 
    .state_id = STATE_SYSTEM_SAFE
};

// CHECKOUT STATES
State tvc_polarity_checkout = {
    .algorithms = {
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

        // TODO: add qauternion algs
        //&compute_quat_err, 
        //&compute_pos_err_landing,
        
        // TODO: add pid algorithms
        //&y_pos_control,
        //&z_pos_control,
        //&y_tilt_control,
        //&z_tilt_control,
        //&altitude_control_landing,
        //&roll_control,
        
        //actuator algs
        &alg_tvc_steering,
        &alg_tvc_moment_to_beta,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=10,
    .alg_enabled = 0xFF, 
    .state_id = STATE_TVC_POLARITY_CHECKOUT
};

State propeller_one_test = {
    .algorithms = {
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

        // TODO: add qauternion algs
        //&compute_quat_err, 
        //&compute_pos_err_landing,
        
        // TODO: add pid algorithms
        //&y_pos_control,
        //&z_pos_control,
        //&y_tilt_control,
        //&z_tilt_control,
        //&altitude_control_landing,
        //&roll_control,
        
        //actuator algs
        &alg_propellor_one,
        &alg_tvc_moment_to_beta,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=10,
    .alg_enabled = 0xFF, 
    .state_id = STATE_PROPELLER_ONE_TEST
};

State propeller_two_test = {
    .algorithms = {
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

        // TODO: add qauternion algs
        //&compute_quat_err, 
        //&compute_pos_err_landing,
        
        // TODO: add pid algorithms
        //&y_pos_control,
        //&z_pos_control,
        //&y_tilt_control,
        //&z_tilt_control,
        //&altitude_control_landing,
        //&roll_control,
        
        //actuator algs
        &alg_propellor_two,
        &alg_tvc_moment_to_beta,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=10,
    .alg_enabled = 0xFF, 
    .state_id = STATE_PROPELLER_TWO_TEST
};

State nav_test = {
    .algorithms = {
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

    }, 
    .algorithm_count=6,
    .alg_enabled = 0xFF, 
    .state_id = STATE_NAV_TEST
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
    tvc_moment_to_beta_init(&alg_tvc_moment_to_beta, sphinx_data.controller_output);
    thrust_scaling_init(&alg_thrust_scaling, &thrust_scaling_config, sphinx_data.controller_output);

    // Testing individual propellors
    prop_steering_init(&alg_propellor_one, &prop_one_test_config, sphinx_data.controller_output);
    prop_steering_init(&alg_propellor_two, &prop_two_test_config, sphinx_data.controller_output);
    
    // more setup if we'd like (ie. global state)
}

State* state_check_for_transitions(PlatformRuntime *runtime, State *curState) {
    if (curState == NULL) return &idle_state; 
    // if (state_equal(curState, STATE_FLIGHT)) {}
    return NULL; 
}