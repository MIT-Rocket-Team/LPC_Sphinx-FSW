#include "kalman.h"
#include "quaternion.h"
#include "kalman_utils.h"

void init_kalman_state(kalman_state* state_to_init, VehicleState* system_state) { 
    state_to_init->cur_state = system_state; 
    memset(state_to_init->covariance, 0, sizeof(state_to_init->covariance)); 
}

// TODO: run every loop and update the state and covariance matrix
void step_kalman_predict(kalman_config* config, kalman_state* state, struct control_output* controller_output, struct system_characteristics* chars, const double* omega_k, double dt) {

    double q_k[4] = {state->cur_state->qw, state->cur_state->qx, state->cur_state->qy, state->cur_state->qz}; 

    // p_k+1 = p_k = v_k dt
    state->cur_state->px = state->cur_state->px + state->cur_state->vx * dt; 
    state->cur_state->py = state->cur_state->py + state->cur_state->vy * dt; 
    state->cur_state->pz = state->cur_state->pz + state->cur_state->vz * dt;



    // v_k+1 = v_k + (accel)dt
    // accel = Q(q_k)TB / m + gN
    double A_tot[3*1]; 
    compute_A_known(q_k, controller_output, chars->m, A_tot); 

    // divide by m to get inertial acceleration and subtract by g_N, gravity in inertial frame
    A_tot[0] = A_tot[0] - GRAVITY_ACCEL; 
    A_tot[1] = A_tot[1]; 
    A_tot[2] = A_tot[2]; 

    // step velocity
    state->cur_state->vx = state->cur_state->vx + A_tot[0] * dt; 
    state->cur_state->vy = state->cur_state->vy + A_tot[1] * dt; 
    state->cur_state->vz = state->cur_state->vz + A_tot[2] * dt; 


    // step quaternion
    // 1/2 * dt * H omega_k
    double phi[3];
    phi[0] = 0.5 * dt * omega_k[0];
    phi[1] = 0.5 * dt * omega_k[1];
    phi[2] = 0.5 * dt * omega_k[2];

    double dq_k[4*1]; 
    quaternion_expq(phi, dq_k); 

    // R(dq_k) * q_k
    double R_dq_k[4*4]; 
    quaternion_R(dq_k, R_dq_k); 
    
    double q_k_new[4*1];
    mul(R_dq_k, q_k, 0, q_k_new, 4, 4, 1); 

    // assign to state
    state->cur_state->qw = q_k_new[0]; 
    state->cur_state->qx = q_k_new[1]; 
    state->cur_state->qy = q_k_new[2]; 
    state->cur_state->qz = q_k_new[3]; 


    double T_B[3*1]; 
    compute_TB(controller_output, T_B); 

    // step kalman covariance
    // compute A
    double A_matrix[9*9];
    compute_A_matrix(q_k, q_k_new, dq_k, T_B, dt, chars->m, A_matrix);

    // compute A^T
    double A_matrix_tran[9*9]; 
    copy(A_matrix, A_matrix_tran, 9, 9); 
    tran(A_matrix_tran, 9, 9); 

    // compute new covariance matrix
    double P_new_noise[9*9]; 
    double P_new[9*9]; 
    double P_interm[9*9]; // P_k * A^T
    mul(state->covariance, A_matrix_tran, 0, P_interm, 9, 9, 9); 
    mul(A_matrix, P_interm, 0, P_new, 9, 9, 9); 

    add(P_new, config->process_noise_cov, P_new_noise, 9, 9, 9); 

    copy(P_new_noise, state->covariance, 9, 9); 
}




