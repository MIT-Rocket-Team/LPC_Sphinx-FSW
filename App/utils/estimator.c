#include "estimator.h"
#include "declareFunctions.h"
#include "quaternion.h"
#include <math.h>

#define PI 3.14159265358979323846

void init_lpf_state(LPF_state* state) {
    state->attitude_lpf[0] = 1; 
    state->attitude_lpf[1] = 0; 
    state->attitude_lpf[2] = 0; 
    state->attitude_lpf[3] = 0; 

    state->bmp_lpf = 0; 
    state->gyro_lpf_rad_s[0] = 0; 
    state->gyro_lpf_rad_s[1] = 0; 
    state->gyro_lpf_rad_s[2] = 0; 

}



void bmp_update(LPF_config* config, LPF_state* state, double bmp_new) {
    state->bmp_lpf = (1-config->bmp_alpha)*state->bmp_lpf + config->bmp_alpha*bmp_new; 
}
void gyro_update(LPF_config* config, LPF_state* state, int32_t* gyro_lsm_new) {
    double gyro_lsm_rad_s[3] = {
        gyro_lsm_new[0] / 1000.0 * PI / 180.0, // millideg/s -> rad/s
        gyro_lsm_new[1] / 1000.0 * PI / 180.0, 
        gyro_lsm_new[2] / 1000.0 * PI / 180.0, 
    }; 

    state->gyro_lpf_rad_s[0] = (1-config->gyro_alpha)*state->gyro_lpf_rad_s[0] + config->gyro_alpha*gyro_lsm_rad_s[0];
    state->gyro_lpf_rad_s[1] = (1-config->gyro_alpha)*state->gyro_lpf_rad_s[1] + config->gyro_alpha*gyro_lsm_rad_s[1];
    state->gyro_lpf_rad_s[2] = (1-config->gyro_alpha)*state->gyro_lpf_rad_s[2] + config->gyro_alpha*gyro_lsm_rad_s[2];
}

void attitude_update(LPF_config* config, LPF_state* state, double* attitude_new) {
    double d = dot(state->attitude_lpf, attitude_new, 4); 
    if (d < 0) {
        attitude_new[0] = -attitude_new[0]; 
        attitude_new[1] = -attitude_new[1]; 
        attitude_new[2] = -attitude_new[2]; 
        attitude_new[3] = -attitude_new[3]; 
    }

    quaternion_norm(attitude_new); 

    double attitude_L_tran[4*4]; 
    quaternion_L(state->attitude_lpf, attitude_L_tran); 
    tran(attitude_L_tran, 4, 4); 

    double qe[4*1]; 
    mul(attitude_L_tran, attitude_new, 0, qe, 4, 4, 1);
    
    quaternion_norm(qe); 
    
    double w = qe[0]; 
    double x = qe[1]; 
    double y = qe[2]; 
    double z = qe[3];


    w = min(max(w, -1), 1); // can't ever be too safe!

    
    double s = sqrt(x * x + y * y + z * z); 

    if (s <= 1e-8) {
        // we've gotten too close to the target, might as well snap to the target, otherwise we might get nan's
        state->attitude_lpf[0] = attitude_new[0]; 
        state->attitude_lpf[1] = attitude_new[1]; 
        state->attitude_lpf[2] = attitude_new[2]; 
        state->attitude_lpf[3] = attitude_new[3]; 
        return; 
    }

    double alpha_phi = config->attitude_alpha * acos(w); 
    double sin_alpha_phi_s = sin(alpha_phi) / s; 
    double qe_alpha[4] = {cos(alpha_phi), x * sin_alpha_phi_s, y * sin_alpha_phi_s, z * sin_alpha_phi_s}; 

    double attitude_L[4*4]; 
    quaternion_L(state->attitude_lpf, attitude_L); 
    mul(attitude_L, qe_alpha, 0, state->attitude_lpf, 4, 4, 1); 

    // normalize quaternions after calcs
    quaternion_norm(state->attitude_lpf); 
}