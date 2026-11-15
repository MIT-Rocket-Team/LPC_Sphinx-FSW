#include "ekf_predict.h"
#include "platform_runtime.h"
#include <string.h>
#include "quaternion.h"

#define MDPS_TO_RADS (1e-3 * 3.14159265358979323846 / 180.0)   // millideg/s -> rad/s

void ekf_predict_init(Algorithm *alg, kalman_state *state, const EkfPredictConfig *config, const EkfPredictParams *params) {
    alg->start = ekf_predict_start;
    alg->loop = ekf_predict_loop;
    alg->stop = ekf_predict_stop;

    alg->configs = config;
    alg->context = state;
    alg->params = params;

    alg->thread_idx = THREAD_50HZ;
}

void ekf_predict_start(Algorithm *self, PlatformRuntime *runtime) {}

void ekf_predict_loop(Algorithm *self, PlatformRuntime *runtime) {
    const EkfPredictConfig *config = (const EkfPredictConfig *)self->configs;
    kalman_state *state = (kalman_state *)self->context;
    const EkfPredictParams *params = (const EkfPredictParams *)self->params;

    // TODO: figure out if this should be just bias subtraction (so we don't get hella lag) or if using the LPF'd version is fine
    double omega[3] = {
        params->imu_readings->gyro_filtered_mdps[0] * MDPS_TO_RADS,
        params->imu_readings->gyro_filtered_mdps[1] * MDPS_TO_RADS,
        params->imu_readings->gyro_filtered_mdps[2] * MDPS_TO_RADS,
    };

    static control_output no_thrust = {0};
    control_output *controller_output = params->controller_output ? params->controller_output : &no_thrust;

    step_kalman_predict((kalman_config *)config->config, state, controller_output, (system_characteristics *)config->chars, omega, config->dt, config->on_pad);
}

void ekf_predict_stop(Algorithm *self, PlatformRuntime *runtime) {}

void step_kalman_predict(kalman_config* config, kalman_state* state, control_output* controller_output, system_characteristics* chars, const double* omega_k, double dt, bool on_pad) {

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
    A_tot[0] = A_tot[0]; 
    A_tot[0] -= (on_pad ? 0.0 : GRAVITY_ACCEL);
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

    quaternion_norm(q_k_new);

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

void init_kalman_state(kalman_state* state_to_init, VehicleState* system_state) {
    state_to_init->cur_state = system_state;
    memset(state_to_init->covariance, 0, sizeof(state_to_init->covariance));   // needs <string.h>
}