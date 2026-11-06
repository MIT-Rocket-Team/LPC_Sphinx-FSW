#ifndef __PID_H__
#define __PID_H__
#include "sphinx_data.h"

typedef struct {
    double bmp_alpha; 
    double gyro_alpha; 
    double attitude_alpha; 
} LPF_config; 

typedef struct {
    double bmp_lpf; 
    double gyro_lpf_rad_s[3]; 
    double attitude_lpf[4]; 
} LPF_state; 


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
    VehicleState* state_ref; 
    VehicleState* state_est; 

    PID_state alt_pid_state; 
    // ypos = yPositionController()
    // zpos = zPositionController()
    PID_state y_tilt_state; 
    PID_state z_tilt_state; 
    
    PID_state roll_state; 
} Controller_state; 


double update_pid_altitude(PID_state* state, VehicleState* state_ref, VehicleState* state_est, double dt);
double update_pid_tilt(PID_state* pid_state, double v_error, double thrust, double gyro_reading, VehicleState* state_ref, VehicleState* state_est, double dt);
double update_pid_roll(PID_state* pid_state, double v1_error, double gyro_x, VehicleState* state_ref, VehicleState* state_est, double dt);

int init_controller_state(Controller_state* state, 
    const PID_config* alt_pid_config, 
    const PID_config* y_tilt_config, 
    const PID_config* z_tilt_config, 
    const PID_config* roll_config, 
    VehicleState* state_ref, VehicleState* state_est);

void update_all_controllers(struct system_characteristics* chars, Controller_state* state, LPF_state* lpf_data, struct control_output* output, double dt); 

#endif