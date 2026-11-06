#include "prop_steering.h"

void prop_steering_init(Algorithm *alg, const system_characteristics* config, PropSteeringParams* params) {
    alg->start = prop_steering_start;
    alg->loop = prop_steering_loop;
    alg->stop = prop_steering_stop;

    alg->configs = config;
    alg->params = params;

    alg->thread_idx = 1;
}

void prop_steering_start(Algorithm *self, PlatformRuntime *runtime);
void prop_steering_loop(Algorithm *self, PlatformRuntime *runtime);
void prop_steering_stop(Algorithm *self, PlatformRuntime *runtime);