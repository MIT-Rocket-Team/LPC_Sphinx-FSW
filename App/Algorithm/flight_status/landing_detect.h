#ifndef __LANDING_DETECT_H__
#define __LANDING_DETECT_H__

#include <stdbool.h>
#include <stdint.h>
#include "algorithm.h"
#include "sphinx_data.h"
#include "platform_runtime.h"

typedef struct {
    double max_alt_m;     // max altitude
    double max_speed_mps; // max velocity
    double accel_tol_g;   // acceleration
    uint32_t hold_ms;     // how long all three must hold
} LandingDetectConfig;

typedef struct {
    const VehicleState *state_est;
    const ImuReadings *imu;
    bool *flag;           
} LandingDetectParams;

void landing_detect_init(Algorithm *alg, const LandingDetectConfig *config, const LandingDetectParams *params, uint32_t *since_ms);
void landing_detect_start(Algorithm *self, PlatformRuntime *runtime);
void landing_detect_loop(Algorithm *self, PlatformRuntime *runtime);
void landing_detect_stop(Algorithm *self, PlatformRuntime *runtime);

#endif