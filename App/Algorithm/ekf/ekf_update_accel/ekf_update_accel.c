#include "ekf_update_accel.h"
#include "sphinx_data.h"
#include "platform_runtime.h"
#include "quaternion.h"
#include <math.h>
#include <string.h>


void accel_update_init(Algorithm* alg, kalman_state* state,  const KalmanAccelConfig* accel_config, control_output* controller_output) {
    alg->start = accel_update_start; 
    alg->loop = accel_update_loop; 
    alg->stop = accel_update_stop;

    alg->configs = accel_config;
    alg->context = state;
    alg->params = controller_output;

    alg->thread_idx = THREAD_50HZ; 
}

void accel_update_start(Algorithm *self, PlatformRuntime *runtime) {}


// Used to be update 
void accel_update_loop(Algorithm *self, PlatformRuntime *runtime) {
    const KalmanAccelConfig* accel_config = (const KalmanAccelConfig*)self->configs;
    kalman_config* config = (kalman_config*)accel_config->config;   // cast: math helpers take non-const
    const system_characteristics* chars = accel_config->chars;
    kalman_state* state = (kalman_state*)self->context;
    control_output* controller_output = (control_output*)self->params;

    ImuReadings* imu = sphinx_data.imu_readings;

    if (!imu->available) return;     // make sure you only read once
    imu->available = false;
    double* accel_lsm_new = imu->accel_filtered_mg;
    
    // convert milliG -> G -> acceleration
    double accel_lsm[3] = {
        accel_lsm_new[0] / 1000.0 * GRAVITY_ACCEL, 
        accel_lsm_new[1] / 1000.0 * GRAVITY_ACCEL, 
        accel_lsm_new[2] / 1000.0 * GRAVITY_ACCEL
    };
    
    double q_k[4] = {state->cur_state->qw, state->cur_state->qx, state->cur_state->qy, state->cur_state->qz}; 


    // compute innovation
    // a_known_net = Q(q_k)TB / m + gN
    double A_tot[3*1]; 
    compute_A_known(q_k, controller_output, chars->m, A_tot); 

    double A_actual[3*1]; 
    // subtract by g_N, gravity in inertial frame
    A_actual[0] = A_tot[0] + (accel_config->on_pad ? GRAVITY_ACCEL : 0.0);
    // being on the ground will cause this estimate to drift downwards, but our barometer should correct for it
    A_actual[1] = A_tot[1]; 
    A_actual[2] = A_tot[2]; 

    // compute QT
    double QTq_k[3*3];  
    quaternion_Q(q_k, QTq_k);
    tran(QTq_k, 3, 3); 

    double predicted_accel[3*1]; 
    mul(QTq_k, A_actual, 0, predicted_accel, 3, 3, 1); 

    // computed innovation!
    double innovation[3*1]; 
    innovation[0] = accel_lsm[0] - predicted_accel[0]; 
    innovation[1] = accel_lsm[1] - predicted_accel[1]; 
    innovation[2] = accel_lsm[2] - predicted_accel[2]; 


    double Cq_new[3*3]; // C_q,k+1
    compute_attitude_jacobian(q_k, A_actual, Cq_new); 

    double C_new[3*9]; // C_k+1 
    zeros(C_new, 3, 9); 

    // insert C_q,k+1 block into the last 3 columns of C_new to complete the matrix
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            C_new[r * 9 + (c + 6)] = Cq_new[r * 3 + c];
        }
    }

    double C_new_trans[9*3];
    copy(C_new, C_new_trans, 3, 9); 
    tran(C_new_trans, 3, 9); 

    // compute innovation covariance
    double S_new_noise[3*3]; // C_(k+1) * P_(k+1) * C^T_(k+1) + W
    double S_new[3*3]; // C_(k+1) * P_(k+1) * C^T_(k+1)
    double S_interm[9*3]; // P_(k+1) * C^T_(k+1)
    mul(state->covariance, C_new_trans, 0, S_interm, 9, 9, 3); 
    mul(C_new, S_interm, 0, S_new, 3, 9, 3); 
    add(S_new, config->accel_cov, S_new_noise, 3, 3, 3); 

    // compute kalman gain
    double S_inverse[3*3]; // S^-1 
    copy(S_new_noise, S_inverse, 3, 3);
    inv(S_inverse, 3);  

    double K_new_interm[9*3]; // C^T_(k+1) * S^-1_(k+1)
    double K_new[9*3]; // P_(k+1) * C^T_(k+1) * S^-1_(k+1)
    mul(C_new_trans, S_inverse, 0, K_new_interm, 9, 3, 3); 
    mul(state->covariance, K_new_interm, 0, K_new, 9, 9, 3); 

    // update
    double output[9*1];
    mul(K_new, innovation, 0, output, 9, 3, 1); 

    // phi = last 3 vals of kalman output
    double phi[3] = {output[6], output[7], output[8]}; 

    // update q, the quaternion
    double Lq[4*4]; 
    quaternion_L(q_k, Lq);

    // clamp so the sqrt never sees a negative (|phi| > 1 on a large correction),
    // then normalize so the correction quaternion stays unit length
    double phi_sq = phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2];
    double phi_transformed[4*1] = {sqrt(fmax(0.0, 1.0 - phi_sq)), phi[0], phi[1], phi[2]};
    quaternion_norm(phi_transformed);

    double q_new[4*1]; 
    mul(Lq, phi_transformed, 0, q_new, 4, 4, 1); 

    quaternion_norm(q_new); 

    state->cur_state->qw = q_new[0]; 
    state->cur_state->qx = q_new[1]; 
    state->cur_state->qy = q_new[2]; 
    state->cur_state->qz = q_new[3]; 

    // update covariance matrix
    // first term
    double KC_new[9 * 9];
    mul(K_new, C_new, 0, KC_new, 9, 3, 9);

    double I_minus_KC[9 * 9];
    for (int r = 0; r < 9; ++r) {
        for (int c = 0; c < 9; ++c) {
            double I_val = (r == c) ? 1.0 : 0.0;
            I_minus_KC[r * 9 + c] = I_val - KC_new[r * 9 + c];
        }
    }

    double I_minus_KC_trans[9*9]; 
    copy(I_minus_KC, I_minus_KC_trans, 9, 9); 
    tran(I_minus_KC_trans, 9, 9);

    double P_new_interm_first[9*9];
    double P_new_first[9*9]; // first term of P_new
    mul(state->covariance, I_minus_KC_trans, 0, P_new_interm_first, 9, 9, 9);   
    mul(I_minus_KC, P_new_interm_first, 0, P_new_first, 9, 9, 9);
    
    
    // second term
    double K_trans[3*9]; 
    copy(K_new, K_trans, 9, 3); 
    tran(K_trans, 9, 3);

    double P_new_interm_second[3*9];
    double P_new_second[9*9]; // second term of P_new
    mul(config->accel_cov, K_trans, 0, P_new_interm_second, 3, 3, 9); 
    mul(K_new, P_new_interm_second, 0, P_new_second, 9, 3, 9); 

    // computed P_new!
    double P_new[9*9]; 
    add(P_new_first, P_new_second, P_new, 9, 9, 9); 

    memcpy(state->covariance, P_new, sizeof(state->covariance)); 

}

void accel_update_stop(Algorithm *self, PlatformRuntime *runtime) {}