#include "prop_steering.h"

static void write_props(control_output *output, PlatformRuntime *runtime) {
    if (runtime == NULL || runtime->io == NULL) return;
    if (runtime->io->pwm_top_write != NULL) runtime->io->pwm_top_write(output->props_top_pwm);
    if (runtime->io->pwm_bottom_write != NULL) runtime->io->pwm_bottom_write(output->props_btm_pwm);
}

void prop_steering_init(Algorithm *alg, const system_characteristics *config, control_output *output) {
    alg->start = prop_steering_start;
    alg->loop = prop_steering_loop;
    alg->stop = prop_steering_stop;

    alg->configs = config;
    alg->params = output;

    alg->thread_idx = THREAD_30HZ;
}

void prop_steering_start(Algorithm *self, PlatformRuntime *runtime) {}

void prop_steering_loop(Algorithm *self, PlatformRuntime *runtime) {
    const system_characteristics *chars = (const system_characteristics *)self->configs;
    control_output *output = (control_output *)self->params;
    if (chars == NULL || output == NULL) return;

    double top = output->thrust / chars->kt + 1.0 / (1.0 + chars->c) * output->moment / chars->ktheta;
    double btm = output->thrust / chars->kt - chars->c / (1.0 + chars->c) * output->moment / chars->ktheta;

    output->props_top_pwm = (uint16_t) lround(sqrt(fmax(top, 0.0)) + PROP_PWM_OFFSET);
    output->props_btm_pwm = (uint16_t) lround(sqrt(fmax(btm, 0.0)) + PROP_PWM_OFFSET);
    write_props(output, runtime);
}

void prop_steering_stop(Algorithm *self, PlatformRuntime *runtime) {
    control_output *output = (control_output *)self->params;
    if (output == NULL) return;
    output->props_top_pwm = 0;
    output->props_btm_pwm = 0;
    write_props(output, runtime);
}