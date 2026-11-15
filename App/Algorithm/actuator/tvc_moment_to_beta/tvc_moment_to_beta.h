#ifndef __TVC_MOMENT_TO_BETA_H__
#define __TVC_MOMENT_TO_BETA_H__

#include "algorithm.h"
#include "sphinx_data.h"
#include "interpolate.h"
#include "platform_runtime.h"
#include <math.h>



void tvc_moment_to_beta_init(Algorithm *alg, control_output* output);

void tvc_moment_to_beta_start(Algorithm *self, PlatformRuntime *runtime);
void tvc_moment_to_beta_loop(Algorithm *self, PlatformRuntime *runtime);
void tvc_moment_to_beta_stop(Algorithm *self, PlatformRuntime *runtime);

#endif