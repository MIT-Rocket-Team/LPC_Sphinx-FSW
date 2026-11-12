#ifndef __ALG_GENERIC_PID_UPDATE_H__
#define __ALG_GENERIC_PID_UPDATE_H__

#include "algorithm.h"
#include "sphinx_data.h"

// Derivative calculation mode
typedef enum {
    PID_DERIV_CALCULATED = 0,
    PID_DERIV_EXTERNAL_PTR
} PID_DerivMode;

// Single-loop gains & limits
typedef struct {
    double kP;
    double kI;
    double kD;
    double tau;
    double tau_d;
    double output_min;
    double output_max;
    double tilt_L;
    double dt;
} PID_config;

// Single-loop dynamic state
typedef struct {
    double P;
    double I;
    double D;
    double prevError;
    double prevDeriv;
    double prevOutput;
} PID_state;

// // Writable state memory across all 6 axes
// typedef struct {
//     PID_state alt_pid_state;
//     PID_state y_pos_pid_state;
//     PID_state z_pos_pid_state;
//     PID_state y_tilt_state;
//     PID_state z_tilt_state;
//     PID_state roll_state;
// } PID_context;

// // Read-only configurations for all 6 control axes
// typedef struct {
//     PID_config alt_config;
//     PID_config y_pos_config;
//     PID_config z_pos_config;
//     PID_config y_tilt_config;
//     PID_config z_tilt_config;
//     PID_config roll_config;
//     struct system_characteristics chars;
// } PID_configs;

// Dynamic runtime sensor, reference, and output pointers
// typedef struct {
//     const VehicleState* state_ref;
//     const VehicleState* state_est;
//     const LPF_state* lpf_data;
//     struct control_output* output;
// } PID_params;

typedef struct {
    const double *error_src;           // Pointer to calculated error (or computed inside loop)
    PID_DerivMode deriv_mode;    // PID_DERIV_CALCULATED vs PID_DERIV_EXTERNAL_PTR
    const double *gyro_rate_ptr; // Pointer to specific axis inside lpf_data->gyro_lpf_rad_s
    const double *scale_factor;  // Pointer to dynamic scale factor (or NULL for 1.0)
} PID_params;

typedef struct {
    PID_state* state_pid_alt;
    PID_state* state_pid_y_pos;
    PID_state* state_pid_z_pos;
    PID_state* state_pid_y_tilt;
    PID_state* state_pid_z_tilt;
    PID_state* state_pid_roll;
} Kinematics_Params;



typedef struct {
    double x_error;
    double y_error;
    double z_error;
    double v1_error;
    double v2_error;
    double v3_error;
    double vertical_efficiency;
    double tilt_scale_y;
    double tilt_scale_z;
} KinematicsBuffer;

extern KinematicsBuffer kinematics_buffer;

double pid_update(
    PID_state* pid_state,
    const PID_config* config,
    double error,
    PID_DerivMode deriv_mode,
    const double* deriv_ptr,
    double output_scale_factor
);

// Kinematics Lifecycle Declarations
void kinematics_init(Algorithm *alg, Kinematics_Params *params); 
void kinematics_loop(Algorithm *self, PlatformRuntime *runtime); 

// Framework Lifecycle Declarations
void generic_pid_update_init(Algorithm *alg, const PID_config *config, PID_state *state, PID_params *params);
void generic_pid_update_start(Algorithm *self, PlatformRuntime *runtime);
void generic_pid_update_loop(Algorithm *self, PlatformRuntime *runtime);
void generic_pid_update_stop(Algorithm *self, PlatformRuntime *runtime);

#endif // __ALG_GENERIC_PID_UPDATE_H__
