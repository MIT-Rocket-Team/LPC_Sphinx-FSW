#ifndef __TVC_STEERING_H__
#define __TVC_STEERING_H__
#define RAD_TO_DEG (180.0 / M_PI)

#include "algorithm.h"
#include "sphinx_data.h"
#include "interpolate.h"
#include "platform_runtime.h"
#include <math.h>

typedef struct {
    double *y_angle, *y_servo, *z_angle, *z_servo;
    bool y_zero, z_zero;
} TvcSteeringConfig;


void tvc_steering_init(Algorithm *alg, const TvcSteeringConfig *config, control_output *output);
void tvc_steering_start(Algorithm *self, PlatformRuntime *runtime);
void tvc_steering_loop(Algorithm *self, PlatformRuntime *runtime);
void tvc_steering_stop(Algorithm *self, PlatformRuntime *runtime);

#endif