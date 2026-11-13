#include "tvc_steering.h"

// TODO: make sure the start + stop conditions are right
static void write_servos(const TvcSteeringConfig *config, control_output *output, PlatformRuntime *runtime, double beta_y_rad, double beta_z_rad) {
    output->tvc_y_deg = (uint16_t) lround(interpolate(beta_y_rad * RAD_TO_DEG, config->y_angle, config->y_servo));
    output->tvc_z_deg = (uint16_t) lround(interpolate(beta_z_rad * RAD_TO_DEG, config->z_angle, config->z_servo));

    if (runtime == NULL || runtime->io == NULL) return;
    if (runtime->io->tvc_y_write != NULL) runtime->io->tvc_y_write(output->tvc_y_deg);
    if (runtime->io->tvc_z_write != NULL) runtime->io->tvc_z_write(output->tvc_z_deg);
}

void tvc_steering_init(Algorithm *alg, const TvcSteeringConfig *config, control_output *output) {
    alg->start = tvc_steering_start;
    alg->loop = tvc_steering_loop;
    alg->stop = tvc_steering_stop;

    alg->configs = config;
    alg->params = output;

    alg->thread_idx = THREAD_50HZ;
}

void tvc_steering_start(Algorithm *self, PlatformRuntime *runtime) {
    const TvcSteeringConfig *config = (const TvcSteeringConfig *)self->configs;
    control_output *output = (control_output *)self->params;
    if (config == NULL || output == NULL) return;

    write_servos(config, output, runtime, 0.0, 0.0);
}

void tvc_steering_loop(Algorithm *self, PlatformRuntime *runtime) {
    const TvcSteeringConfig *config = (const TvcSteeringConfig *)self->configs;
    control_output *output = (control_output *)self->params;
    if (config == NULL || output == NULL) return;

    write_servos(config, output, runtime, output->beta_y_rad, output->beta_z_rad);
}

void tvc_steering_stop(Algorithm *self, PlatformRuntime *runtime) {
    const TvcSteeringConfig *config = (const TvcSteeringConfig *)self->configs;
    control_output *output = (control_output *)self->params;
    if (config == NULL || output == NULL) return;

    write_servos(config, output, runtime, 0.0, 0.0);
}