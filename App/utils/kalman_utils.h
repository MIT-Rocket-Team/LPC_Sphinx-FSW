#ifndef __KALMAN_UTILS_H__
#define __KALMAN_UTILS_H__

#include "pid.h"
#include "drivers.h"
#include "quaternion.h"

void compute_TB(struct control_output* controller_output, double* TB_out);

void compute_A_known(const double* q_k, struct control_output* controller_output, double mass, double* A_known);


void compute_attitude_jacobian(const double* q, const double* v, double* jacobian);

// TODO: check this: written by gemini :P
// Helper to assemble the 9x9 Jacobian A matrix
void compute_A_matrix(const double* q_k, const double* q_k_new, const double* dq_k, 
                      const double* T_B, double dt, double mass, double* A);

#endif