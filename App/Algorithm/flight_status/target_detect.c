#include "target_detect.h"
#include <math.h>

static bool held_for(uint32_t *since_ms, bool condition, uint32_t now_ms, uint32_t hold_ms) {
    if (!condition) {
        *since_ms = 0;
        return false;
    }
    if (*since_ms == 0) {
        *since_ms = now_ms + 1;
    }
    return (now_ms + 1 - *since_ms) >= hold_ms;
}

static double norm3(double x, double y, double z) {
    return sqrt(x * x + y * y + z * z);
}

void target_detect_init(Algorithm *alg, const TargetDetectConfig *config, const TargetDetectParams *params, uint32_t *since_ms) {
    alg->start = target_detect_start;
    alg->loop = target_detect_loop;
    alg->stop = target_detect_stop;

    alg->configs = config;
    alg->params = params;
    alg->context = since_ms;

    alg->thread_idx = THREAD_50HZ;
}

void target_detect_start(Algorithm *self, PlatformRuntime *runtime) {
    const TargetDetectParams *params = (const TargetDetectParams *)self->params;
    uint32_t *since_ms = (uint32_t *)self->context;
    if (params == NULL || since_ms == NULL) return;

    *since_ms = 0; 
    *params->flag = false;
}

void target_detect_loop(Algorithm *self, PlatformRuntime *runtime) {
    const TargetDetectConfig *config = (const TargetDetectConfig *)self->configs;
    const TargetDetectParams *params = (const TargetDetectParams *)self->params;
    uint32_t *since_ms = (uint32_t *)self->context;
    if (config == NULL || params == NULL || since_ms == NULL || runtime == NULL || runtime->io == NULL) return;

    const VehicleState *est = params->state_est;
    const VehicleState *ref = params->state_ref;

    double pos_err = norm3(est->px - ref->px, est->py - ref->py, est->pz - ref->pz);
    double speed   = norm3(est->vx, est->vy, est->vz);
    bool inside = pos_err < config->pos_tol_m && speed < config->vel_tol_mps;

    if (held_for(since_ms, inside, runtime->io->get_time_ms(), config->hold_ms)) {
        *params->flag = true;  
    }
}

void target_detect_stop(Algorithm *self, PlatformRuntime *runtime) {}