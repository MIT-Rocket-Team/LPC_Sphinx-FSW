#include "states_config.h"
#include "sphinx_data.h"
#include "read_alt.h"
#include "read_imu.h"
#include "read_gps.h"
#include "read_magn.h"
#include "alg_radio_receive.h"
#include "alg_radio_send.h"
#include "alg_health_check.h"
#include "alg_generic_pid_update.h"
#include "update_all_controllers.h"
#include "config.h"
#include "ekf_update_gps.h"
#include "sphinx_data.h"
#include "ekf_update_accel.h"
#include "ekf_update_magn.h"
#include "ekf_update_alt.h"
#include "ekf_predict.h"
#include "tvc_moment_to_beta.h"
#include "prop_steering.h"
#include "tvc_steering.h"
#include "thrust_scaling.h"

// independent PID algs
Algorithm alg_kinematics;

Algorithm alg_pid_alt_ascent;
Algorithm alg_pid_alt_hover;
Algorithm alg_pid_alt_primary_descent;
Algorithm alg_pid_alt_terminal_descent;
Algorithm alg_pid_alt_landing;

Algorithm alg_pid_y_pos;
Algorithm alg_pid_z_pos;
Algorithm alg_pid_y_tilt;
Algorithm alg_pid_z_tilt;
Algorithm alg_pid_roll;
Algorithm alg_update_controllers;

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

Algorithm alg_ekf_update_accel;
Algorithm alg_ekf_update_gps;
Algorithm alg_ekf_update_magn;
Algorithm alg_ekf_update_baro;
Algorithm alg_ekf_update_tof;
Algorithm alg_ekf_predict;
Algorithm alg_ekf_predict_ground;
Algorithm alg_ekf_update_accel_ground;

Algorithm alg_board_health_check;
Algorithm alg_radio_send;
Algorithm alg_radio_receive;

// flight status detectors
Algorithm alg_target_detect;
Algorithm alg_landing_detect;
TargetDetectParams target_detect_params;
LandingDetectParams landing_detect_params;
uint32_t target_detect_since_ms;   // context: (time condition became true + 1), 0 = not true
uint32_t landing_detect_since_ms;

// ACTUATORs
Algorithm alg_prop_steering;
Algorithm alg_tvc_steering;
Algorithm alg_tvc_moment_to_beta;
Algorithm alg_thrust_scaling;

Algorithm alg_propellor_one;
Algorithm alg_propellor_two;

Algorithm alg_tvc_servo_y;
Algorithm alg_tvc_servo_z;

Algorithm altitude_control_ascent;

//structs
ImuCalibrate imu_biases;
MagnCalibrate magn_biases;
AltCalibrate baro_biases;
AltCalibrate tof_biases;

ImuCalibrateParams imu_calibrate_params;
AltCalibrateParams baro_calibrate_params;
AltCalibrateParams tof_calibrate_params;
MagnCalibrateParams magn_calibrate_params;
ImuCalibrateConfig imu_calibrate_config;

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


//PID dynamic state instances
PID_state state_pid_alt;
PID_state state_pid_y_pos;
PID_state state_pid_z_pos;
PID_state state_pid_y_tilt;
PID_state state_pid_z_tilt;
PID_state state_pid_roll;

//pid setup

PID_params alt_params = {
    .error_src     = &kinematics_buffer.x_error,
    .deriv_mode    = PID_DERIV_CALCULATED,
    .gyro_rate_ptr = NULL,
    .scale_factor  = &kinematics_buffer.vertical_efficiency
};

PID_params y_tilt_params = {
    .error_src     = &kinematics_buffer.v2_error,
    .deriv_mode    = PID_DERIV_EXTERNAL_PTR,
    .gyro_rate_ptr = NULL,
    .scale_factor  = &kinematics_buffer.tilt_scale_y
};

PID_params z_tilt_params = {
    .error_src     = &kinematics_buffer.v3_error,
    .deriv_mode    = PID_DERIV_EXTERNAL_PTR,
    .gyro_rate_ptr = NULL,
    .scale_factor  = &kinematics_buffer.tilt_scale_z
};

PID_params roll_params = {
    .error_src     = &kinematics_buffer.v1_error,
    .deriv_mode    = PID_DERIV_EXTERNAL_PTR,
    .gyro_rate_ptr = NULL,
    .scale_factor  = NULL
};

PID_params y_pos_params = {
    .error_src     = &kinematics_buffer.y_error,
    .deriv_mode    = PID_DERIV_CALCULATED,
    .gyro_rate_ptr = NULL,
    .scale_factor  = NULL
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
    .state_pid_z_tilt = &state_pid_z_tilt, 
};

Kinematics_Params kinematics_params = {
    .state_pid_alt = &state_pid_alt, 
    .state_pid_roll = &state_pid_roll,
    .state_pid_y_tilt = &state_pid_y_tilt, 
    .state_pid_z_tilt = &state_pid_z_tilt,
    .state_pid_y_pos = &state_pid_y_pos, 
    .state_pid_z_pos = &state_pid_z_pos 
};
// PRE FLIGHT STATES

State idle_state = {
    // ONLY READ RADIO ON IDLE STATE
    .algorithms = {
        
        &alg_radio_receive, 
        &alg_radio_send,

        // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,

        // EKF
        &alg_ekf_predict_ground,
        &alg_ekf_update_accel_ground,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro
    }, 
    .algorithm_count = 13, 
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_IDLE
};

State startup_state = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,

        // EKF
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro

    },
    .algorithm_count = 13, 
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_STARTUP
};

State imu_calibration_state = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        &alg_calibrate_imu,
        &alg_read_imu
    },
    .algorithm_count = 4, 
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_IMU_CALIBRATION
};

State magn_calibration_state = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        &alg_calibrate_magn,
        &alg_read_magn,
    },
    .algorithm_count = 4, 
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_MAGN_CALIBRATION
};

State baro_calibration_state = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        &alg_calibrate_baro,
        &alg_read_baro,
    },
    .algorithm_count = 4, 
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_BARO_CALIBRATION
};

State tof_calibration_state = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        &alg_read_tof,
        &alg_calibrate_tof,
    },
    .algorithm_count = 4, 
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_TOF_CALIBRATION
};

// OFF NOMINAL STATES
State abort_state = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,

        // EKF
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro

    },
    .algorithm_count = 13, 
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_ABORT
};

State emergency_landing_state = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,

        // EKF
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

        &alg_landing_detect,
    },
    .algorithm_count = 14, 
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_EMERGENCY_LANDING
};

// FLIGHT STATES
State ascent = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,

        // EKF
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,
        
        //PID UPDATE
        &alg_pid_y_pos,
        &alg_pid_z_pos,
        &alg_pid_y_tilt,
        &alg_pid_z_tilt,
        &alg_pid_alt_ascent,
        &alg_pid_roll,
        &alg_kinematics,
        &alg_update_controllers,
        
        //actuator algs
        &alg_prop_steering,
        &alg_tvc_moment_to_beta,
        &alg_tvc_steering,
        &alg_thrust_scaling
    },
    .algorithm_count = 25, 
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_ASCENT
};


State hover = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        // ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

         // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,

        // PID update algs
        &alg_pid_y_pos,
        &alg_pid_z_pos,
        &alg_pid_y_tilt,
        &alg_pid_z_tilt,
        &alg_pid_alt_hover,
        &alg_pid_roll,
        &alg_kinematics,
        &alg_update_controllers,
        
        // actuator algs
        &alg_prop_steering,
        &alg_tvc_moment_to_beta,
        &alg_tvc_steering,
        &alg_thrust_scaling,
        &alg_target_detect,
    }, 
    .algorithm_count=26,
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_HOVER
};

State primary_descent = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

         // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,
        
        //PID update algs
        &alg_pid_y_pos,
        &alg_pid_z_pos,
        &alg_pid_y_tilt,
        &alg_pid_z_tilt,
        &alg_pid_alt_primary_descent,
        &alg_pid_roll,
        &alg_kinematics,
        &alg_update_controllers,
        
        //actuator algs
        &alg_prop_steering,
        &alg_tvc_moment_to_beta,
        &alg_tvc_steering,
        &alg_thrust_scaling
    }, 
    .algorithm_count=25,
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_PRIMARY_DESCENT
};

State terminal_descent = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

         // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,

        //PID update algs
        &alg_pid_y_pos,
        &alg_pid_z_pos,
        &alg_pid_y_tilt,
        &alg_pid_z_tilt,
        &alg_pid_alt_terminal_descent,
        &alg_pid_roll,
        &alg_kinematics,
        &alg_update_controllers,
        
        //actuator algs
        &alg_prop_steering,
        &alg_tvc_moment_to_beta,
        &alg_tvc_steering,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=25,
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_TERMINAL_DESCENT
};

State landing = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

         // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,
        
        //PID update algorithms
        &alg_pid_y_pos,
        &alg_pid_z_pos,
        &alg_pid_y_tilt,
        &alg_pid_z_tilt,
        &alg_pid_alt_landing,
        &alg_pid_roll,
        &alg_kinematics,
        &alg_update_controllers,
        
        //actuator algs
        &alg_prop_steering,
        &alg_tvc_moment_to_beta,
        &alg_tvc_steering,
        &alg_thrust_scaling,
        &alg_landing_detect,
    }, 
    .algorithm_count=26,
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_LANDING
};

State system_safe = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

         // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,
    }, 
    .algorithm_count=13,
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_SYSTEM_SAFE
};

// CHECKOUT STATES
State tvc_polarity_checkout = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
         // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,

        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro, 

        //PID update algs
        &alg_pid_y_tilt,
        &alg_pid_z_tilt,
        &alg_pid_alt_ascent,
        &alg_kinematics,
        &alg_update_controllers,
        
        //actuator algs
        &alg_tvc_moment_to_beta,
        &alg_tvc_steering,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=25,
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_TVC_POLARITY_CHECKOUT
};

State propeller_one_test = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
         // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,

        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,
        
        //PID update algs
        &alg_pid_y_pos,
        &alg_pid_z_pos,
        &alg_pid_y_tilt,
        &alg_pid_z_tilt,
        &alg_pid_roll,
        &alg_pid_alt_ascent,
        &alg_kinematics,
        &alg_update_controllers,
        
        //actuator algs
        &alg_propellor_one,
        &alg_tvc_moment_to_beta,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=25,
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_PROPELLER_ONE_TEST
};

State propeller_two_test = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
         // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,

        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,
        
        //PID update algorithms
        &alg_pid_y_pos,
        &alg_pid_z_pos,
        &alg_pid_y_tilt,
        &alg_pid_z_tilt,
        &alg_pid_roll,
        &alg_pid_alt_ascent,
        &alg_kinematics,
        &alg_update_controllers,
        
        //actuator algs
        &alg_propellor_two,
        &alg_tvc_moment_to_beta,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=25,
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_PROPELLER_TWO_TEST
};

State TVCServoOneTest = {
.algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

         // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,
        
        //PID update algorithms
        &alg_pid_y_pos,
        &alg_pid_z_pos,
        &alg_pid_y_tilt,
        &alg_pid_z_tilt,
        &alg_pid_roll,
        &alg_pid_alt_ascent,
        &alg_kinematics,
        &alg_update_controllers,
        
        //actuator algs
        &alg_tvc_moment_to_beta,
        &alg_tvc_servo_y,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=25,
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_TVC_SERVO_ONE_TEST
};

State TVCServoTwoTest = {
    .algorithms = {
        &alg_radio_receive, 
        &alg_radio_send,
         // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,

        //ekf algs
        &alg_ekf_predict,
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,
        
        //PID update algorithms
        &alg_pid_y_pos,
        &alg_pid_z_pos,
        &alg_pid_y_tilt,
        &alg_pid_z_tilt,
        &alg_pid_roll,
        &alg_pid_alt_ascent,
        &alg_kinematics,
        &alg_update_controllers,
        
        //actuator algs
        &alg_tvc_moment_to_beta,
        &alg_tvc_servo_z,
        &alg_thrust_scaling,
    }, 
    .algorithm_count=25,
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_TVC_SERVO_TWO_TEST
};

State nav_test = {
    .algorithms = {

        
        &alg_radio_receive, 
        &alg_radio_send,

        //ekf algs
        &alg_ekf_predict_ground,
        &alg_ekf_update_accel_ground,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro,

         // READ SENSORS
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_gps,
        &alg_read_imu,
        &alg_read_magn,
    },
    .algorithm_count=13,
    .alg_enabled = 0xFFFFFFFF, 
    .state_id = STATE_NAV_TEST
};



bool state_transition_allowed(FlightStates current, FlightStates next) {
    switch (current) {
        case STATE_IDLE:
            return next == STATE_IMU_CALIBRATION ||
                   next == STATE_MAGN_CALIBRATION ||
                   next == STATE_TOF_CALIBRATION ||
                   next == STATE_BARO_CALIBRATION ||
                   next == STATE_TVC_POLARITY_CHECKOUT ||
                //    next == STATE_TVC_SERVO_ONE_TEST ||
                //    next == STATE_TVC_SERVO_TWO_TEST ||
                   next == STATE_PROPELLER_ONE_TEST ||
                   next == STATE_PROPELLER_TWO_TEST ||
                   next == STATE_NAV_TEST ||
                   next == STATE_STARTUP;
        case STATE_IMU_CALIBRATION:
            return next == STATE_MAGN_CALIBRATION || next == STATE_IDLE;
        case STATE_MAGN_CALIBRATION:
            return next == STATE_TOF_CALIBRATION || next == STATE_IDLE;
        case STATE_TOF_CALIBRATION:
            return next == STATE_BARO_CALIBRATION || next == STATE_IDLE;
        case STATE_BARO_CALIBRATION:
            return next == STATE_STARTUP || next == STATE_IDLE;
        case STATE_TVC_POLARITY_CHECKOUT:
        // case STATE_TVC_SERVO_ONE_TEST:
        // case STATE_TVC_SERVO_TWO_TEST:
        case STATE_PROPELLER_ONE_TEST:
        case STATE_PROPELLER_TWO_TEST:
        case STATE_NAV_TEST:
            return next == STATE_IDLE || next == STATE_STARTUP;
        case STATE_STARTUP:
            return next == STATE_ASCENT || next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_ASCENT:
            return next == STATE_HOVER || next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_HOVER:
            return next == STATE_PRIMARY_DESCENT || next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_PRIMARY_DESCENT:
            return next == STATE_TERMINAL_DESCENT || next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_TERMINAL_DESCENT:
            return next == STATE_LANDING || next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_LANDING:
            return next == STATE_SYSTEM_SAFE || next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_SYSTEM_SAFE:
            return next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_ABORT:
            return false;
        case STATE_EMERGENCY_LANDING:
            return false;
        default:
            return false;
    }
}