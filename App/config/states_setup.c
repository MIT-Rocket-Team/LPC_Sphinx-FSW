#include "states_setup.h"

void state_setup(PlatformRuntime *runtime) {
    // init radio algs
    radio_send_init(&alg_radio_send); 
    radio_receive_init(&alg_radio_receive); 


    // init pid algorithms
    // TODO: figure out gyro_filtered_mdps vs gyro_mdps
    if (sphinx_data.imu_readings != NULL) {
        roll_params.gyro_rate_ptr   = &sphinx_data.imu_readings->gyro_filtered_mdps[0];
        y_tilt_params.gyro_rate_ptr = &sphinx_data.imu_readings->gyro_filtered_mdps[1];
        z_tilt_params.gyro_rate_ptr = &sphinx_data.imu_readings->gyro_filtered_mdps[2];
    }
    // KINEMATICS ALG
    kinematics_init(&alg_kinematics, &kinematics_params);
    
    // PID ALGS
    generic_pid_update_init(&alg_pid_alt_ascent, &alt_ascent_config, &state_pid_alt, &alt_params);
    generic_pid_update_init(&alg_pid_alt_hover, &alt_hover_config, &state_pid_alt, &alt_params);
    generic_pid_update_init(&alg_pid_alt_primary_descent, &alt_primary_descent_config, &state_pid_alt, &alt_params);
    generic_pid_update_init(&alg_pid_alt_terminal_descent, &alt_terminal_descent_config, &state_pid_alt, &alt_params);
    generic_pid_update_init(&alg_pid_alt_landing, &alt_landing_config, &state_pid_alt, &alt_params);

    generic_pid_update_init(&alg_pid_y_pos,  &y_pos_config,  &state_pid_y_pos, &y_pos_params);
    generic_pid_update_init(&alg_pid_z_pos,  &z_pos_config,  &state_pid_z_pos, &z_pos_params);
    generic_pid_update_init(&alg_pid_y_tilt, &y_tilt_config, &state_pid_y_tilt, &y_tilt_params);
    generic_pid_update_init(&alg_pid_z_tilt, &z_tilt_config, &state_pid_z_tilt, &z_tilt_params);
    generic_pid_update_init(&alg_pid_roll,   &roll_config,   &state_pid_roll, &roll_params);

    update_all_controllers_init(&alg_update_controllers, &pid_allupdate_params);

    
    // READ ALGS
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

    // CALIBRATION
    imu_calibrate_params = (ImuCalibrateParams) {.biases=&imu_biases, .readings=sphinx_data.imu_readings};
    imu_calibrate_config = (ImuCalibrateConfig) {.gravity=9.81};

    tof_calibrate_params = (AltCalibrateParams) {.biases=&tof_biases, .readings=sphinx_data.tof_readings};
    baro_calibrate_params = (AltCalibrateParams) {.biases=&baro_biases, .readings=sphinx_data.baro_readings};
    magn_calibrate_params = (MagnCalibrateParams) {.biases=&magn_biases, .readings=sphinx_data.magn_readings};

    imu_calibrate_init(&alg_calibrate_imu, &imu_calibrate_params, &imu_calibrate_config);
    alt_calibrate_init(&alg_calibrate_baro, &baro_calibrate_params);
    alt_calibrate_init(&alg_calibrate_tof, &tof_calibrate_params);
    magn_calibrate_init(&alg_calibrate_magn, &magn_calibrate_params);

    // KALMAN FILTER
    init_kalman_state(&ekf_state, sphinx_data.state_est);

    // EKF PRAMS
    ekf_predict_params.imu_readings = sphinx_data.imu_readings;
    ekf_predict_params.controller_output = sphinx_data.controller_output;

    // PREDICT
    ekf_predict_init(&alg_ekf_predict, &ekf_state, &ekf_predict_config, &ekf_predict_params);

    // EKF UPDATE
    accel_update_init(&alg_ekf_update_accel, &ekf_state, &kalman_accel_config, sphinx_data.controller_output); // Note: PID needs to be implemented
    gps_update_init(&alg_ekf_update_gps, &ekf_state, &kalman_gps_config, sphinx_data.gps_readings);
    magn_update_init(&alg_ekf_update_magn, &ekf_state, &kalman_magn_config, sphinx_data.magn_readings);
    alt_update_init(&alg_ekf_update_baro,&ekf_state, &kalman_altim_config, sphinx_data.baro_readings);
    alt_update_init(&alg_ekf_update_tof,&ekf_state, &kalman_altim_config, sphinx_data.tof_readings);
    ekf_predict_init(&alg_ekf_predict_ground, &ekf_state, &ekf_predict_ground_config, &ekf_predict_params);
    accel_update_init(&alg_ekf_update_accel_ground, &ekf_state, &kalman_accel_ground_config, sphinx_data.controller_output);

    for (int i = 0; i < 9; i++) ekf_state.covariance[i * 9 + i] = kalman_initial_cov_diag[i];

    // ACTUATOR
    prop_steering_init(&alg_prop_steering, &prop_config, sphinx_data.controller_output);
    tvc_steering_init(&alg_tvc_steering, &tvc_config, sphinx_data.controller_output);
    tvc_moment_to_beta_init(&alg_tvc_moment_to_beta, sphinx_data.controller_output);
    thrust_scaling_init(&alg_thrust_scaling, &thrust_scaling_config, sphinx_data.controller_output);

    // Testing individual propellors
    prop_steering_init(&alg_propellor_one, &prop_one_test_config, sphinx_data.controller_output);
    prop_steering_init(&alg_propellor_two, &prop_two_test_config, sphinx_data.controller_output);

    // Testing individual servos
    tvc_steering_init(&alg_tvc_servo_y, &tvc_config_y, sphinx_data.controller_output);
    tvc_steering_init(&alg_tvc_servo_z, &tvc_config_z, sphinx_data.controller_output);

    
    // FLIGHT STATUS (set the flags read by states_transitions.c)
    target_detect_params = (TargetDetectParams){
        .state_est = sphinx_data.state_est,
        .state_ref = sphinx_data.state_ref,
        .flag = &sphinx_data.target_achieved_flag
    };
    landing_detect_params = (LandingDetectParams){
        .state_est = sphinx_data.state_est,
        .imu = sphinx_data.imu_readings,
        .flag = &sphinx_data.landing_successful_flag
    };
    target_detect_init(&alg_target_detect, &target_detect_config, &target_detect_params, &target_detect_since_ms);
    landing_detect_init(&alg_landing_detect, &landing_detect_config, &landing_detect_params, &landing_detect_since_ms);

    // more setup if we'd like (ie. global state)
}