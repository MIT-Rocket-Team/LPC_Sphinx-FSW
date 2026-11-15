#include "tvc_moment_to_beta.h"
#include "config.h"

void tvc_moment_to_beta_init(Algorithm *alg, control_output* output) {
    alg->start = tvc_moment_to_beta_start;
    alg->loop = tvc_moment_to_beta_loop;
    alg->stop = tvc_moment_to_beta_stop;
    
    alg->params = output;

    alg->thread_idx = THREAD_50HZ;

    if (output != NULL && output != NULL) {
        output->tvc_y_deg = 0;
        output->tvc_z_deg = 0;
    }
}

void tvc_moment_to_beta_start(Algorithm* self, PlatformRuntime* runtime) {}

void tvc_moment_to_beta_loop(Algorithm* self, PlatformRuntime* runtime) {
    control_output* output = (control_output*) self->params;
    
    double beta_y_rad = output->beta_y_rad;
    double beta_z_rad = output->beta_z_rad;

    double Y_OFFSET = 0; 
    double Z_OFFSET = 0; 
    
    output->beta_y_rad = beta_y_rad; 
    output->beta_z_rad = beta_z_rad; 
    
    output->tvc_y_deg = (uint16_t)lround(interpolate(beta_y_rad * RAD_TO_DEG, Y_angle, Y_servo) + Y_OFFSET);
    output->tvc_z_deg = (uint16_t)lround(interpolate(beta_z_rad * RAD_TO_DEG, Z_angle, Z_servo) + Z_OFFSET);

}

void tvc_moment_to_beta_stop(Algorithm* self, PlatformRuntime* runtime) {}
