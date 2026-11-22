#ifndef __TARGET_DETECT_H__
#define __TARGET_DETECT_H__

#include <stdbool.h>
#include <stdint.h>
#include "algorithm.h"
#include "sphinx_data.h"
#include "platform_runtime.h"

typedef struct {
    double pos_tol_m;     // max distance from target position
    double vel_tol_mps;   // max velocity
    uint32_t hold_ms;     // how long the conditions must hold
} TargetDetectConfig;

typedef struct {
    const VehicleState *state_est;
    const VehicleState *state_ref;
    bool *flag;           
} TargetDetectParams;

void target_detect_init(Algorithm *alg, const TargetDetectConfig *config, const TargetDetectParams *params, uint32_t *since_ms);
void target_detect_start(Algorithm *self, PlatformRuntime *runtime);
void target_detect_loop(Algorithm *self, PlatformRuntime *runtime);
void target_detect_stop(Algorithm *self, PlatformRuntime *runtime);

#endif