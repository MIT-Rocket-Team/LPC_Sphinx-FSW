#include "tvc_moment_to_beta.h"
#include "config.h"

void tvc_moment_to_beta_init(Algorithm *alg, TVCMomentToBetaParams* params) {
    alg->start = tvc_moment_to_beta_start;
    alg->loop = tvc_moment_to_beta_loop;
    alg->stop = tvc_moment_to_beta_stop;
    
    alg->params = params;

    alg->thread_idx = 1;

    if (params != NULL && params->output != NULL) {
        params->output->tvc_y_deg = 0;
        params->output->tvc_z_deg = 0;
    }
}

void tvc_moment_to_beta_start(Algorithm* self, PlatformRuntime* runtime) {}

void tvc_moment_to_beta_loop(Algorithm* self, PlatformRuntime* runtime) {
    TVCMomentToBetaParams* params = (TVCMomentToBetaParams*) self->params;
    control_output* output = params->output;
    
    double beta_y_rad = params->beta_y_rad;
    double beta_z_rad = params->beta_z_rad;

    double Y_OFFSET = 0; 
    double Z_OFFSET = 0; 
    
    output->beta_y_rad = beta_y_rad; 
    output->beta_z_rad = beta_z_rad; 
    
    output->tvc_y_deg = interpolate(beta_y_rad, Y_angle, Y_servo) + Y_OFFSET;
    output->tvc_z_deg = interpolate(beta_z_rad, Z_angle, Z_servo) + Z_OFFSET;

}

void tvc_moment_to_beta_stop(Algorithm* self, PlatformRuntime* runtime) {}
