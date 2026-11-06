#ifndef __PROP_STEERING_H__
#define __PROP_STEERING_H__

#include "algorithm.h"
#include "sphinx_data.h"
#include "platform_runtime.h"
#include <math.h>

typedef struct {
    control_output* output;
} TVCSteeringParams;


void tvc_steering_init(Algorithm *alg, const system_characteristics* config, TVCSteeringParams* params);

void tvc_steering_start(Algorithm *self, PlatformRuntime *runtime);
void tvc_steering_loop(Algorithm *self, PlatformRuntime *runtime);
void tvc_steering_stop(Algorithm *self, PlatformRuntime *runtime);

#endif