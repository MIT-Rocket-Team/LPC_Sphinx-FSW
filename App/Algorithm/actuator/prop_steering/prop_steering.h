#ifndef __PROP_STEERING_H__
#define __PROP_STEERING_H__
#define PROP_PWM_OFFSET 1000.0 

#include "algorithm.h"
#include "sphinx_data.h"
#include "platform_runtime.h"
#include <math.h>

void prop_steering_init(Algorithm *alg, const system_characteristics *config, control_output *output);

void prop_steering_start(Algorithm *self, PlatformRuntime *runtime);
void prop_steering_loop(Algorithm *self, PlatformRuntime *runtime);
void prop_steering_stop(Algorithm *self, PlatformRuntime *runtime);

#endif