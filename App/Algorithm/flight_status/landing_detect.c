#include "landing_detect.h"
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

void landing_detect_init(Algorithm *alg, const LandingDetectConfig *config, const LandingDetectParams *params, uint32_t *since_ms) {
    alg->start = landing_detect_start;
    alg->loop = landing_detect_loop;
    alg->stop = landing_detect_stop;

    alg->configs = config;
    alg->params = params;
    alg->context = since_ms;

    alg->thread_idx = THREAD_50HZ;
}

void landing_detect_start(Algorithm *self, PlatformRuntime *runtime) {
    const LandingDetectParams *params = (const LandingDetectParams *)self->params;
    uint32_t *since_ms = (uint32_t *)self->context;
    if (params == NULL || since_ms == NULL) return;

    *since_ms = 0;
    *params->flag = false;
}

void landing_detect_loop(Algorithm *self, PlatformRuntime *runtime) {
    const LandingDetectConfig *config = (const LandingDetectConfig *)self->configs;
    const LandingDetectParams *params = (const LandingDetectParams *)self->params;
    uint32_t *since_ms = (uint32_t *)self->context;
    if (config == NULL || params == NULL || since_ms == NULL || runtime == NULL || runtime->io == NULL) return;

    const VehicleState *est = params->state_est;
    const double *a_mg = params->imu->accel_filtered_mg;

    double speed   = norm3(est->vx, est->vy, est->vz);
    double accel_g = norm3(a_mg[0], a_mg[1], a_mg[2]) / 1000.0;   // milli-g -> g

    bool on_ground = est->px < config->max_alt_m &&
                     speed < config->max_speed_mps &&
                     fabs(accel_g - 1.0) < config->accel_tol_g;

    if (held_for(since_ms, on_ground, runtime->io->get_time_ms(), config->hold_ms)) {
        *params->flag = true;
    }
}

void landing_detect_stop(Algorithm *self, PlatformRuntime *runtime) {}