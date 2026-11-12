#include "read_magn.h"

void magn_read_init(Algorithm* alg, const MagnReadParams* params, const MagnLpfConfig* config, MagnLpfState* state) {
    alg->start = magn_read_start;
    alg->loop  = magn_read_loop;
    alg->stop  = magn_read_stop;

    alg->context = state;
    alg->configs = config;
    alg->params  = params;

    alg->thread_idx = THREAD_30HZ; // TODO: thread idx may be changed (depends on this sensor's data rate)
}

void magn_read_start(Algorithm *self, PlatformRuntime *runtime) {}

void magn_read_loop(Algorithm *self, PlatformRuntime *runtime) {
    const MagnLpfConfig *config = (const MagnLpfConfig *)self->configs;
    MagnLpfState *state = (MagnLpfState *)self->context;
    const MagnReadParams *params = (const MagnReadParams *)self->params;
    if (params == NULL || runtime->io->magn_read == NULL) return;
    MagnReadings *magn = params->readings;
    const MagnCalibrate *biases = params->biases;

    // read w new value
    if (runtime->io->magn_read(magn) != 0) return;

    for (int i = 0; i < 3; i++) { // TODO: maybe change this because linear LPF may not work, instead convert to a quaternion and use attitude_update
        if (!state->initialized) {
            state->magn_filtered[i] = magn->magn_mg[i] - biases->magn_bias[i]; 
        } else {
            state->magn_filtered[i] = lpf(state->magn_filtered[i], magn->magn_mg[i] - biases->magn_bias[i], config->alpha); // TODO: what do we do abt scale
        }
        magn->magn_filtered_mg[i] = state->magn_filtered[i];
    }
    state->initialized = true;
    magn->available = true;
}

void magn_read_stop(Algorithm *self, PlatformRuntime *runtime) {}

void attitude_update(double attitude_lpf[4], double attitude_alpha, double* attitude_new) {
    double d = dot(attitude_lpf, attitude_new, 4); 
    if (d < 0) {
        attitude_new[0] = -attitude_new[0]; 
        attitude_new[1] = -attitude_new[1]; 
        attitude_new[2] = -attitude_new[2]; 
        attitude_new[3] = -attitude_new[3]; 
    }

    quaternion_norm(attitude_new); 

    double attitude_L_tran[4*4]; 
    quaternion_L(attitude_lpf, attitude_L_tran); 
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
        attitude_lpf[0] = attitude_new[0]; 
        attitude_lpf[1] = attitude_new[1]; 
        attitude_lpf[2] = attitude_new[2]; 
        attitude_lpf[3] = attitude_new[3]; 
        return; 
    }

    double alpha_phi = attitude_alpha * acos(w); 
    double sin_alpha_phi_s = sin(alpha_phi) / s; 
    double qe_alpha[4] = {cos(alpha_phi), x * sin_alpha_phi_s, y * sin_alpha_phi_s, z * sin_alpha_phi_s}; 

    double attitude_L[4*4]; 
    quaternion_L(attitude_lpf, attitude_L); 
    mul(attitude_L, qe_alpha, 0, attitude_lpf, 4, 4, 1); 

    // normalize quaternions after calcs
    quaternion_norm(attitude_lpf); 
}