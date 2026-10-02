#ifndef __PID_H__
#define __PID_H__
#include "core.h"
#include "drivers.h"
#include "estimator.h"

typedef struct {
    double kP; 
    double kI; 
    double kD;
    double tau; 
    double tau_d; 
    double output_min; 
    double output_max; 

    // tilt only
    double tilt_L;
} PID_config; 

typedef struct {
    PID_config config;

    double prevDeriv; 
    double prevOutput; 
    double prevError; 

    double P; 
    double I; 
    double D; 
} PID_state; 

typedef struct {
    double px; 
    double py; 
    double pz; 

    double vx; 
    double vy; 
    double vz;
    
    double qw;  
    double qx; 
    double qy;
    double qz;
} State; 

typedef struct {
    State* state_ref; 
    State* state_est; 

    PID_state alt_pid_state; 
    // ypos = yPositionController()
    // zpos = zPositionController()
    PID_state y_tilt_state; 
    PID_state z_tilt_state; 
    
    PID_state roll_state; 
} Controller_state; 


double update_pid_altitude(PID_state* state, State* state_ref, State* state_est, double dt);
double update_pid_tilt(PID_state* pid_state, double v_error, double thrust, double gyro_reading, State* state_ref, State* state_est, double dt);
double update_pid_roll(PID_state* pid_state, double v1_error, double gyro_x, State* state_ref, State* state_est, double dt);

int init_controller_state(Controller_state* state, 
    const PID_config* alt_pid_config, 
    const PID_config* y_tilt_config, 
    const PID_config* z_tilt_config, 
    const PID_config* roll_config, 
    State* state_ref, State* state_est);

void update_all_controllers(struct system_characteristics* chars, Controller_state* state, LPF_state* lpf_data, struct control_output* output, double dt); 


#endif