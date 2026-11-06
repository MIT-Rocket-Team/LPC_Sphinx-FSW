#include "tvc_steering.h"

void tvc_steering_init(Algorithm *alg, const system_characteristics* config, TVCSteeringParams* params) {
    alg->start = tvc_steering_start;
    alg->loop = tvc_steering_loop;
    alg->stop = tvc_steering_stop;

    alg->configs = config;
    alg->params = params;

    alg->thread_idx = 1;
}

void tvc_steering_start(Algorithm *self, PlatformRuntime *runtime);
void tvc_steering_loop(Algorithm *self, PlatformRuntime *runtime);
void tvc_steering_stop(Algorithm *self, PlatformRuntime *runtime);