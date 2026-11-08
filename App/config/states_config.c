#include "states_config.h"
#include "read_alt.h"
#include "read_imu.h"
#include "read_gps.h"
#include "read_magn.h"
#include "alg_generic_pid_update.h"
#include "update_all_controllers.h"
#include "config.h"
#include "ekf_update_gps.h"
#include "sphinx_data.h"
#include "ekf_update_accel.h"
#include "ekf_update_magn.h"
#include "ekf_update_alt.h"
#include "ekf_predict.h"


//dt for PID control
const double controller_dt = 1.0/50.0;


// algorithms (may need to move to separate file)
// independent PID algs
Algorithm alg_kinematics;
Algorithm alg_pid_alt;
Algorithm alg_pid_y_pos;
Algorithm alg_pid_z_pos;
Algorithm alg_pid_y_tilt;
Algorithm alg_pid_z_tilt;
Algorithm alg_pid_roll;
Algorithm alg_update_controllers;

Algorithm alg_read_tof;
Algorithm alg_read_baro;
Algorithm alg_read_imu;
Algorithm alg_read_gps;
Algorithm alg_read_magn;

Algorithm alg_ekf_update_accel;
Algorithm alg_ekf_update_gps;
Algorithm alg_ekf_update_magn;
Algorithm alg_ekf_update_baro;
Algorithm alg_ekf_update_tof;
Algorithm alg_ekf_predict;

ImuCalibrate imu_biases;
MagnCalibrate magn_biases;
ImuReadParams imu_read_params;
MagnReadParams magn_read_params;

kalman_state ekf_state;
EkfPredictParams ekf_predict_params;
AltimeterReadings tof_read_params;
AltimeterReadings baro_read_params;
AltLpfState baro_lpf_state;
AltLpfState tof_lpf_state;
ImuLpfState imu_lpf_state;
GpsLpfState gps_lpf_state;
MagnLpfState magn_lpf_state;


//PID dynamic state instances
PID_state state_pid_alt;
PID_state state_pid_y_pos;
PID_state state_pid_z_pos;
PID_state state_pid_y_tilt;
PID_state state_pid_z_tilt;
PID_state state_pid_roll;

//pid setup
const PID_config alt_config = {
    .kP = 10,
    .kI = .4494,
    .kD = 25,
    .tau = .1,
    .tau_d = .0005,
    .output_min = 7.848,
    .output_max = 12.753,
    .tilt_L = 0,
    .dt = controller_dt,
};

PID_params alt_params = {
    .error_src     = &kinematics_buffer.x_error,
    .deriv_mode    = PID_DERIV_CALCULATED,
    .gyro_rate_ptr = NULL,
    .scale_factor  = &kinematics_buffer.vertical_efficiency
};

const PID_config y_tilt_config = {
    .kP = 0.7,
    .kI = 0.5,
    .kD = 0.2,
    .tau = 0.1,
    .tau_d = 0.0005,
    .output_min = -0.1745,
    .output_max = 0.1745,
    .tilt_L = 0.107442,
    .dt = controller_dt,
};

PID_params y_tilt_params = {
    .error_src     = &kinematics_buffer.v2_error,
    .deriv_mode    = PID_DERIV_EXTERNAL_PTR,
    .gyro_rate_ptr = NULL,
    .scale_factor  = &kinematics_buffer.tilt_scale_y
};


const PID_config z_tilt_config = {
    .kP = -0.7,
    .kI = -0.5,
    .kD = -0.2,
    .tau = 0.1,
    .tau_d = 0.0005,
    .output_min = -0.1745,
    .output_max = 0.1745,
    .tilt_L = 0.107442,
    .dt = controller_dt,
};

PID_params z_tilt_params = {
    .error_src     = &kinematics_buffer.v3_error,
    .deriv_mode    = PID_DERIV_EXTERNAL_PTR,
    .gyro_rate_ptr = NULL,
    .scale_factor  = &kinematics_buffer.tilt_scale_z
};

const PID_config roll_config = {
    .kP = 0.00056,
    .kI = 0.0056,
    .kD = 0.056,
    .tau = 0.1,
    .tau_d = 0.0005,
    .output_min = -0.00056,
    .output_max = 0.00056,
    .tilt_L = 0.0,
    .dt = controller_dt,
};

PID_params roll_params = {
    .error_src     = &kinematics_buffer.v1_error,
    .deriv_mode    = PID_DERIV_EXTERNAL_PTR,
    .gyro_rate_ptr = NULL,
    .scale_factor  = NULL
};

//z and y pos set as 0 for first flight, change later.
const PID_config y_pos_config = {
    .kP = 0.0,
    .kI = 0.0,
    .kD = 0.0,
    .tau = 0.1,
    .tau_d = 0.0005,
    .output_min = -.1745,
    .output_max = .1745,
    .tilt_L = 0.0,
    .dt = controller_dt,
};

PID_params y_pos_params = {
    .error_src     = &kinematics_buffer.y_error,
    .deriv_mode    = PID_DERIV_CALCULATED,
    .gyro_rate_ptr = NULL,
    .scale_factor  = NULL
};

const PID_config z_pos_config = {
    .kP = 0.0,
    .kI = 0.0,
    .kD = 0.0,
    .tau = 0.1,
    .tau_d = 0.0005,
    .output_min = -.1745,
    .output_max = 0.1745,
    .tilt_L = 0.0,
    .dt = controller_dt,
};

PID_params z_pos_params = {
    .error_src     = &kinematics_buffer.z_error,
    .deriv_mode    = PID_DERIV_CALCULATED,
    .gyro_rate_ptr = NULL,
    .scale_factor  = NULL
};

PID_UpdateAll_Params pid_allupdate_params = {
    .state_pid_alt = &state_pid_alt, 
    .state_pid_roll = &state_pid_roll,
    .state_pid_y_tilt = &state_pid_y_tilt, 
    .state_pid_z_tilt = &state_pid_z_tilt
};

Kinematics_Params kinematics_params = {
    .state_pid_alt = &state_pid_alt, 
    .state_pid_roll = &state_pid_roll,
    .state_pid_y_tilt = &state_pid_y_tilt, 
    .state_pid_z_tilt = &state_pid_z_tilt
};

State idle_state = {
    // ONLY READ ON IDLE STATE
    .algorithms = {
        &alg_read_tof,
        &alg_read_baro
    },
    .algorithm_count = 1,
    .alg_enabled = 0xFFF,
    .state_id = STATE_IDLE
};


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
        &alg_ekf_update_baro,

        //PID UPDATE
        &alg_kinematics,
        &alg_pid_alt,
        &alg_pid_y_pos,
        &alg_pid_z_pos,
        &alg_pid_y_tilt,
        &alg_pid_z_tilt,
        &alg_pid_roll,
        &alg_update_controllers,
    },
    .algorithm_count = 19,
    .alg_enabled = 0xFFF,
    .state_id = STATE_FLIGHT
};

void state_setup(PlatformRuntime *runtime) {
    // init read algorithms
    baro_lpf_state = (AltLpfState){0};
    tof_lpf_state = (AltLpfState){0};
    imu_lpf_state = (ImuLpfState){0};
    gps_lpf_state = (GpsLpfState){0};
    magn_lpf_state = (MagnLpfState){0};

    // read algs
    alt_read_init(&alg_read_tof, sphinx_data.tof_readings,  &tof_lpf_config, &tof_lpf_state);
    alt_read_init(&alg_read_baro, sphinx_data.baro_readings,  &baro_lpf_config, &baro_lpf_state);
    imu_read_init(&alg_read_imu, sphinx_data.imu_readings, &imu_lpf_config, &imu_lpf_state);
    gps_read_init(&alg_read_gps, sphinx_data.gps_readings, &gps_lpf_config, &gps_lpf_state);
    magn_read_init(&alg_read_magn, sphinx_data.magn_readings, &magn_lpf_config, &magn_lpf_state);



    // init predict
    ekf_predict_init(&alg_ekf_predict, &ekf_state, &ekf_predict_config, &ekf_predict_params);

    // init update algs
    accel_update_init(&alg_ekf_update_accel, &ekf_state, &kalman_accel_config, sphinx_data.controller_output); // Note: PID needs to be implemented
    gps_update_init(&alg_ekf_update_gps, &ekf_state, &kalman_gps_config, sphinx_data.gps_readings);
    magn_update_init(&alg_ekf_update_magn, &ekf_state, &kalman_magn_config, sphinx_data.magn_readings);
    alt_update_init(&alg_ekf_update_baro,&ekf_state, &kalman_altim_config, sphinx_data.baro_readings);
    alt_update_init(&alg_ekf_update_tof,&ekf_state, &kalman_altim_config, sphinx_data.tof_readings);


    // Init Kalman filter
    init_kalman_state(&ekf_state, sphinx_data.state_est);

    // set parameters for ekf
    ekf_predict_params.imu_readings = sphinx_data.imu_readings;
    ekf_predict_params.controller_output = sphinx_data.controller_output;

    for (int i = 0; i < 9; i++) ekf_state.covariance[i * 9 + i] = kalman_initial_cov_diag[i];


    if (sphinx_data.imu_readings != NULL) {
        roll_params.gyro_rate_ptr   = &sphinx_data.imu_readings->gyro_mdps[0];
        y_tilt_params.gyro_rate_ptr = &sphinx_data.imu_readings->gyro_mdps[1];
        z_tilt_params.gyro_rate_ptr = &sphinx_data.imu_readings->gyro_mdps[2];
    }
    //initialize kinematics alg
    kinematics_init(&alg_kinematics, &kinematics_params);
    //initialize pid algs
    generic_pid_update_init(&alg_pid_alt,    &alt_config,    &state_pid_alt, &alt_params);
    generic_pid_update_init(&alg_pid_y_pos,  &y_pos_config,  &state_pid_y_pos, &y_pos_params);
    generic_pid_update_init(&alg_pid_z_pos,  &z_pos_config,  &state_pid_z_pos, &z_pos_params);
    generic_pid_update_init(&alg_pid_y_tilt, &y_tilt_config, &state_pid_y_tilt, &y_tilt_params);
    generic_pid_update_init(&alg_pid_z_tilt, &z_tilt_config, &state_pid_z_tilt, &z_tilt_params);
    generic_pid_update_init(&alg_pid_roll,   &roll_config,   &state_pid_roll, &roll_params);
    update_all_controllers_init(&alg_update_controllers, &pid_allupdate_params);
    // more setup if we'd like (ie. global state)
}



State* state_check_for_transitions(PlatformRuntime *runtime, State *curState) {
    if (curState == NULL) return &idle_state;
    // if (state_equal(curState, STATE_FLIGHT)) {}
    return NULL;
}
