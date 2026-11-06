#ifndef __THRUST_SCALING_H__
#define __THRUST_SCALING_H__

#include "algorithm.h"
#include "sphinx_data.h"
#include "interpolate.h"
#include "platform_runtime.h"
#include <math.h>

typedef struct {
    control_output* output;
    double beta_y_rad;
    double beta_z_rad;
    double thrust;
    double moment;
} ThrustScalingParams;


void thrust_scaling_init(Algorithm *alg, const system_characteristics* config, ThrustScalingParams* params);

void thrust_scaling_start(Algorithm *self, PlatformRuntime *runtime);
void thrust_scaling_loop(Algorithm *self, PlatformRuntime *runtime);
void thrust_scaling_stop(Algorithm *self, PlatformRuntime *runtime);

#endif