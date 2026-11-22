#ifndef __STATES_CONFIG_H__
#define __STATES_CONFIG_H__

#include "state.h"
#include "read_alt.h"
#include "read_imu.h"
#include "read_gps.h"
#include "read_magn.h"
#include "alg_generic_pid_update.h"
#include "alg_radio_send.h"
#include "alg_radio_receive.h"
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
#include "calibrate_alt.h"
#include "calibrate_imu.h"
#include "calibrate_magn.h"

typedef enum {
    // PREFLIGHT STATES
    STATE_IDLE, 
    STATE_IMU_CALIBRATION,
    STATE_MAGN_CALIBRATION,
    STATE_BARO_CALIBRATION,
    STATE_TOF_CALIBRATION,
    STATE_STARTUP,
    // OFF NOMINAL STATES
    STATE_ABORT,
    STATE_EMERGENCY_LANDING,
    // FLIGHT STATES
    STATE_ASCENT,
    STATE_HOVER,
    STATE_PRIMARY_DESCENT,
    STATE_TERMINAL_DESCENT,
    STATE_LANDING,
    STATE_SYSTEM_SAFE,
    // CHECKOUT STATES
    STATE_TVC_POLARITY_CHECKOUT,
    STATE_PROPELLER_ONE_TEST,
    STATE_PROPELLER_TWO_TEST,
    STATE_TVC_SERVO_ONE_TEST,
    STATE_TVC_SERVO_TWO_TEST,
    STATE_NAV_TEST,
} FlightStates; 


static bool state_is_calibration(FlightStates state) {
    return state == STATE_IMU_CALIBRATION ||
           state == STATE_MAGN_CALIBRATION ||
           state == STATE_TOF_CALIBRATION ||
           state == STATE_BARO_CALIBRATION;
}

static bool state_is_checkpoint(FlightStates state) {
    return state == STATE_TVC_POLARITY_CHECKOUT ||
        //    state == STATE_TVC_SERVO_ONE_TEST ||
        //    state == STATE_TVC_SERVO_TWO_TEST ||
           state == STATE_PROPELLER_ONE_TEST ||
           state == STATE_PROPELLER_TWO_TEST ||
           state == STATE_NAV_TEST;
}

static bool state_is_flight(FlightStates state) {
    return state == STATE_STARTUP ||
           state == STATE_ASCENT ||
           state == STATE_HOVER ||
           state == STATE_PRIMARY_DESCENT ||
           state == STATE_TERMINAL_DESCENT ||
           state == STATE_LANDING ||
           state == STATE_SYSTEM_SAFE;
}

static bool state_is_bad(FlightStates state) {
    return state == STATE_ABORT || state == STATE_EMERGENCY_LANDING;
}

// PREFLIGHT STATES
extern State idle_state; 
extern State magn_calibration_state;
extern State imu_calibration_state;
extern State baro_calibration_state;
extern State tof_calibration_state;

// FLIGHT STATES
extern State flight_state;
extern State ascent; 
extern State hover; 
extern State primary_descent;
extern State terminal_descent;
extern State landing;
extern State system_safe; 

// CHECKOUT STATES
extern State tvc_polarity_checkout; 
extern State propeller_one_test; 
extern State propeller_two_test; 
extern State nav_test; 

// OFF NOMINAL STATES
extern State abort_state;
extern State emergency_landing_state;

extern State startup_state;


void state_setup(PlatformRuntime *runtime);
State* state_check_for_transitions(PlatformRuntime *runtime, State *curState);
bool state_transition_allowed(FlightStates current, FlightStates next);

// System Algorithm Instances
extern Algorithm alg_altim_read;
extern Algorithm alg_kalman_accel;
extern Algorithm alg_kalman_gps;
extern Algorithm alg_kalman_magn;
extern Algorithm ekf_predict;

extern Algorithm alg_kinematics;
extern Algorithm alg_pid_alt_ascent;
extern Algorithm alg_pid_alt_hover;
extern Algorithm alg_pid_alt_primary_descent;
extern Algorithm alg_pid_alt_terminal_descent;
extern Algorithm alg_pid_alt_landing;
extern Algorithm alg_pid_y_pos;
extern Algorithm alg_pid_z_pos;
extern Algorithm alg_pid_y_tilt;
extern Algorithm alg_pid_z_tilt;
extern Algorithm alg_pid_roll;
extern Algorithm alg_update_controllers;

extern Algorithm alg_radio_send; 
extern Algorithm alg_radio_receive; 


// Calibrate
extern Algorithm alg_calibrate_imu;
extern Algorithm alg_calibrate_magn;
extern Algorithm alg_calibrate_baro;
extern Algorithm alg_calibrate_tof;

extern Algorithm alg_read_tof;
extern Algorithm alg_read_baro;
extern Algorithm alg_read_imu;
extern Algorithm alg_read_gps;
extern Algorithm alg_read_magn;

extern Algorithm alg_ekf_update_accel;
extern Algorithm alg_ekf_update_gps;
extern Algorithm alg_ekf_update_magn;
extern Algorithm alg_ekf_update_baro;
extern Algorithm alg_ekf_update_tof;
extern Algorithm alg_ekf_predict;
extern Algorithm alg_ekf_predict_ground;
extern Algorithm alg_target_detect;
extern Algorithm alg_landing_detect;
extern TargetDetectParams target_detect_params;
extern LandingDetectParams landing_detect_params;
extern uint32_t target_detect_since_ms;
extern uint32_t landing_detect_since_ms;
extern Algorithm alg_ekf_update_accel_ground;

extern Algorithm alg_prop_steering;
extern Algorithm alg_tvc_steering;
extern Algorithm alg_tvc_moment_to_beta;
extern Algorithm alg_thrust_scaling;

extern Algorithm alg_propellor_one;
extern Algorithm alg_propellor_two;

extern Algorithm alg_tvc_servo_y;
extern Algorithm alg_tvc_servo_z;

extern Algorithm altitude_control_ascent;

//structs
extern ImuCalibrate imu_biases;
extern MagnCalibrate magn_biases;
extern AltCalibrate baro_biases;
extern AltCalibrate tof_biases;

extern kalman_state ekf_state;
extern AltLpfState baro_lpf_state;
extern AltLpfState tof_lpf_state;
extern ImuLpfState imu_lpf_state;
extern GpsLpfState gps_lpf_state;
extern MagnLpfState magn_lpf_state;

extern EkfPredictParams ekf_predict_params;
extern AltReadParams baro_read_params;
extern AltReadParams tof_read_params;
extern ImuReadParams imu_read_params;
extern MagnReadParams magn_read_params;

//Calibration structrs
extern ImuCalibrateParams imu_calibrate_params;
extern AltCalibrateParams baro_calibrate_params;
extern AltCalibrateParams tof_calibrate_params;
extern MagnCalibrateParams magn_calibrate_params;
extern ImuCalibrateConfig imu_calibrate_config;

//PID dynamic state instances
extern PID_state state_pid_alt;
extern PID_state state_pid_y_pos;
extern PID_state state_pid_z_pos;
extern PID_state state_pid_y_tilt;
extern PID_state state_pid_z_tilt;
extern PID_state state_pid_roll;

//PID parameter wiring
extern PID_params y_pos_params;
extern PID_params z_pos_params;
extern PID_params y_tilt_params;
extern PID_params z_tilt_params;
extern PID_params roll_params;
extern PID_params alt_params;
extern Kinematics_Params kinematics_params;
extern PID_UpdateAll_Params pid_allupdate_params;

#endif
