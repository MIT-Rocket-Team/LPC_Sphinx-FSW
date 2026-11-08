#ifndef __STATES_H__
#define __STATES_H__

#include "state.h"
#include "alg_generic_pid_update.h"


typedef enum FlightStates {
    STATE_IDLE,
    STATE_FLIGHT
};

extern State idle_state;
extern State flight_state;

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
