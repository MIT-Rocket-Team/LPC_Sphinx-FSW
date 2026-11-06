#include "thrust_scaling.h"

void thrust_scaling_init(Algorithm *alg, const system_characteristics* config, ThrustScalingParams* params) {
    alg->start = thrust_scaling_start;
    alg->loop = thrust_scaling_loop;
    alg->stop = thrust_scaling_stop;

    alg->configs = config;
    alg->params = params;

    alg->thread_idx = 1;
}

void thrust_scaling_start(Algorithm *self, PlatformRuntime *runtime) {}

// inputs: struct system_characteristics* chars, struct control_output* output, double beta_y_rad, double beta_z_rad, double thrust, double moment

void thrust_scaling_loop(Algorithm *self, PlatformRuntime *runtime) {

    ThrustScalingParams* params = (ThrustScalingParams*) self->params;
    system_characteristics* chars = (system_characteristics*) self->configs;
    double thrust = params->thrust;
    double moment = params->moment;
    control_output* output = params->output;


    double top_pwm = sqrt(thrust / chars->kt + 1.0 / (1+chars->c) * moment / chars->ktheta) + 1000; //compute thrust scaling
    double bottom_pwm = sqrt(thrust / chars->kt - chars->c / (1+chars->c) * moment / chars->ktheta) + 1000; 

    output->moment = moment; 
    output->thrust = thrust; 

    output->props_top_pwm = (uint16_t) top_pwm; 
    output->props_btm_pwm = (uint16_t) bottom_pwm; 
}

void thrust_scaling_stop(Algorithm *self, PlatformRuntime *runtime) {}