#include "ekf_update_alt.h"
#include "sphinx_data.h"
#include "platform_runtime.h"
#include <math.h>
#include <string.h>
#include "quaternion.h"



void alt_update_init(Algorithm* alg, kalman_state* state,  const KalmanAltimConfig* altim_config, AltimeterReadings* altim_readings) {
    alg->start = alt_update_start; 
    alg->loop = alt_update_loop; 
    alg->stop = alt_update_stop;

    alg->configs = altim_config;
    alg->context = state;
    alg->params = altim_readings;

    alg->thread_idx = THREAD_50HZ; 
}

void alt_update_start(Algorithm *self, PlatformRuntime *runtime) {}



void alt_update_loop(Algorithm *self, PlatformRuntime *runtime) {
    const KalmanAltimConfig* altim_config = (const KalmanAltimConfig*)self->configs;
    kalman_config* config = (kalman_config*)altim_config->config;  
    kalman_state* state = self->context;
    AltimeterReadings* altim_reading = (AltimeterReadings*)self->params;

    // make sure only reading once
    if (altim_reading == NULL || !altim_reading->available) return;
    altim_reading->available = false;


    double y_k[1] = {altim_reading->altitude_filtered_m};
    double q_k[4] = {state->cur_state->qw, state->cur_state->qx, state->cur_state->qy, state->cur_state->qz}; 


    // compute innovation
    // r_known = C_{k+1} * x_{k+1|k}
    // build C_{k+1}
    double C_new[1*9]; 
    memset(C_new, 0, sizeof(C_new)); 
    C_new[9*0+0] = 1;
    
    // double cur_pos[3*1] = {state->cur_state->px, state->cur_state->py, state->cur_state->pz}; 

    // // compute predicted position
    // double predicted_y[2*1]; 
    // mul(C_new, cur_pos, 0, predicted_y, 2, 9, 1); 
    double predicted_y[1*1] = {state->cur_state->px}; 

    // computed innovation!
    double innovation[1*1] = {y_k[0] - predicted_y[0]}; 


    // Compute C^T_{k+1}
    double C_new_trans[9*1];
    copy(C_new, C_new_trans, 1, 9); 
    tran(C_new_trans, 1, 9); 

    // compute innovation covariance
    double S_new_noise[1*1]; // C_(k+1) * P_(k+1) * C^T_(k+1) + W
    double S_new[1*1]; // C_(k+1) * P_(k+1) * C^T_(k+1)
    double S_interm[9*1]; // P_(k+1) * C^T_(k+1)
    mul(state->covariance, C_new_trans, 0, S_interm, 9, 9, 1); 
    mul(C_new, S_interm, 0, S_new, 1, 9, 1); 
    add(S_new, config->altim_cov, S_new_noise, 1, 1, 1); 

    // compute kalman gain
    double S_inverse[1*1]; // S^-1  
    copy(S_new_noise, S_inverse, 1, 1);
    inv(S_inverse, 1);  // (lol inversion function not needed here but wtv)

    double K_new_interm[9*1]; // C^T_(k+1) * S^-1_(k+1)
    double K_new[9*1]; // P_(k+1) * C^T_(k+1) * S^-1_(k+1)
    mul(C_new_trans, S_inverse, 0, K_new_interm, 9, 1, 1); 
    mul(state->covariance, K_new_interm, 0, K_new, 9, 9, 1); 

    // update
    // compute x diff
    double x_diff[9*1]; 
    mul(K_new, innovation, 0, x_diff, 9, 1, 1);
    
    // update position and velocity in state (not quaternion yet)
    // TODO: might just be update py and pz, we'll see
    state->cur_state->px += x_diff[0];
    state->cur_state->py += x_diff[1];
    state->cur_state->pz += x_diff[2];
    state->cur_state->vx += x_diff[3];
    state->cur_state->vy += x_diff[4];
    state->cur_state->vz += x_diff[5];

    // phi = last 3 vals of kalman output
    double phi[3] = {x_diff[6], x_diff[7], x_diff[8]}; 

    // update q, the quaternion (might not be necessary?)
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
    mul(K_new, C_new, 0, KC_new, 9, 1, 9);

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
    double K_trans[1*9]; 
    copy(K_new, K_trans, 9, 1); 
    tran(K_trans, 9, 1);

    double P_new_interm_second[1*9];
    double P_new_second[9*9]; // second term of P_new
    mul(config->altim_cov, K_trans, 0, P_new_interm_second, 1, 1, 9); 
    mul(K_new, P_new_interm_second, 0, P_new_second, 9, 1, 9); 

    // computed P_new!
    double P_new[9*9]; 
    add(P_new_first, P_new_second, P_new, 9, 9, 9); 

    memcpy(state->covariance, P_new, sizeof(state->covariance)); 

}

void alt_update_stop(Algorithm *self, PlatformRuntime *runtime) {}




