#ifndef __THRUST_SCALING_H__
#define __THRUST_SCALING_H__

#include "algorithm.h"
#include "sphinx_data.h"
#include "interpolate.h"
#include "platform_runtime.h"
#include <math.h>


void thrust_scaling_init(Algorithm *alg, const system_characteristics* config, control_output* output);

void thrust_scaling_start(Algorithm *self, PlatformRuntime *runtime);
void thrust_scaling_loop(Algorithm *self, PlatformRuntime *runtime);
void thrust_scaling_stop(Algorithm *self, PlatformRuntime *runtime);

#endif