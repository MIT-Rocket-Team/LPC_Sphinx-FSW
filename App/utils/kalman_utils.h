#ifndef __KALMAN_UTILS_H__
#define __KALMAN_UTILS_H__

#include "sphinx_data.h"

#define GRAVITY_ACCEL 9.81

typedef struct {
    VehicleState* cur_state; 
    double covariance[9*9]; 
} kalman_state; 

typedef struct {
    double process_noise_cov[9*9]; 
    
    double accel_cov[3*3];
    double magn_cov[3*3]; 
    double gps_cov[2*2]; 
    double altim_cov[1*1]; 
} kalman_config; 

void compute_TB(control_output* controller_output, double* TB_out);

void compute_A_known(const double* q_k, control_output* controller_output, double mass, double* A_known);


// d[Q(q)^T v]/d(attitude error): inertial -> body
void compute_attitude_jacobian(const double* q, const double* v, double* jacobian);

// d[Q(q) v]/d(attitude error): body -> inertial
void compute_rotation_jacobian(const double* q, const double* v, double* jacobian);

// TODO: check this: written by gemini :P
// Helper to assemble the 9x9 Jacobian A matrix
void compute_A_matrix(const double* q_k, const double* q_k_new, const double* dq_k, 
                      const double* T_B, double dt, double mass, double* A);

#endif