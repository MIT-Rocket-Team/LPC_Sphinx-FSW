#ifndef __PROP_STEERING_H__
#define __PROP_STEERING_H__

#include "algorithm.h"
#include "sphinx_data.h"
#include "platform_runtime.h"
#include <math.h>

typedef struct {
    control_output* output;
} PropSteeringParams;


void prop_steering_init(Algorithm *alg, const system_characteristics* config, PropSteeringParams* params);

void prop_steering_start(Algorithm *self, PlatformRuntime *runtime);
void prop_steering_loop(Algorithm *self, PlatformRuntime *runtime);
void prop_steering_stop(Algorithm *self, PlatformRuntime *runtime);

#endif