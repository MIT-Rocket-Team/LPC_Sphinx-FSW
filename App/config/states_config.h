#ifndef __STATES_H__
#define __STATES_H__

#include "state.h"
#include "alg_generic_pid_update.h"


typedef enum FlightStates {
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
    STATE_FLIGHT
};

// PREFLIGHT STATES
extern State idle_state; 
extern State flight_state; 
extern State magn_calibration_state;
extern State imu_calibration_state;
extern State baro_calibration_state;
extern State tof_calibration_state;

// OFF NOMINAL STATES
extern State abort_state;
extern State emergency_landing_state;

extern State startup_state;


void state_setup(PlatformRuntime *runtime);
State* state_check_for_transitions(PlatformRuntime *runtime, State *curState);

// // Dynamic PID States (Allocated in RAM by states_config.c)
// extern PID_state state_pid_alt;
// extern PID_state state_pid_y_pos;
// extern PID_state state_pid_z_pos;
// extern PID_state state_pid_y_tilt;
// extern PID_state state_pid_z_tilt;
// extern PID_state state_pid_roll;

// // Parameter Wiring (Allocated in RAM by states_config.c)
// extern PID_params alt_params;
// extern PID_params y_pos_params;
// extern PID_params z_pos_params;
// extern PID_params y_tilt_params;
// extern PID_params z_tilt_params;
// extern PID_params roll_params;

// System Algorithm Instances
extern Algorithm alg_altim_read;
extern Algorithm alg_kalman_accel;
extern Algorithm alg_kalman_gps;
extern Algorithm alg_kalman_magn;
extern Algorithm ekf_predict;

extern Algorithm alg_kinematics;
extern Algorithm alg_pid_alt;
extern Algorithm alg_pid_y_pos;
extern Algorithm alg_pid_z_pos;
extern Algorithm alg_pid_y_tilt;
extern Algorithm alg_pid_z_tilt;
extern Algorithm alg_pid_roll;
extern Algorithm alg_update_controllers;


#endif
