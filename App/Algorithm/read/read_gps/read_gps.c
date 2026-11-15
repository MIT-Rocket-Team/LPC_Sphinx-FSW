#include "read_gps.h"
#include "platform_runtime.h"
#include "sphinx_io.h"
#include "lpf.h"

void gps_read_init(Algorithm* alg, GpsReadings* gps_readings, const GpsLpfConfig* config, GpsLpfState* state) {
    alg->start = gps_read_start;
    alg->loop  = gps_read_loop;
    alg->stop  = gps_read_stop;

    alg->context = state;
    alg->configs = config;
    alg->params  = gps_readings;

    alg->thread_idx = THREAD_30HZ; // TODO: thread idx may be changed (depends on this sensor's data rate)
}

// TODO: update alpha dynamically based on GPS update rate and desired cutoff frequency
void gps_read_start(Algorithm *self, PlatformRuntime *runtime) {}

void gps_read_loop(Algorithm *self, PlatformRuntime *runtime) {
    GpsReadings *gps = (GpsReadings *)self->params;
    const GpsLpfConfig *config = (const GpsLpfConfig *)self->configs;
    GpsLpfState *state = (GpsLpfState *)self->context;
    if (gps == NULL || runtime->io->gps_read == NULL) return;

    // static int tick = 0;
    // if (tick++ % 5 != 0) return;   // new fix every 100 ms

    // read w new value
    if (runtime->io->gps_read(gps) != 0) return;

    double alpha = gps_alpha(config, gps);

    if (alpha <= 0.0) return;

    if (!state->initialized) {
        state->north_filtered_m = gps->north_m;
        state->east_filtered_m = gps->east_m;
    } else {
        state->north_filtered_m = lpf(state->north_filtered_m, gps->north_m, alpha);
        state->east_filtered_m = lpf(state->east_filtered_m, gps->east_m, alpha);
    }
    gps->north_filtered_m = state->north_filtered_m;
    gps->east_filtered_m = state->east_filtered_m;

    state->initialized = true;
    gps->available = true;
}

void gps_read_stop(Algorithm *self, PlatformRuntime *runtime) {}

static double gps_alpha(const GpsLpfConfig *config, GpsReadings *gps_readings) {
    double w_fix;
    switch (gps_readings->fix_quality){
        case 1:  w_fix = 0.83; break;   // GPS: 3.0 m CEP
        case 2:  w_fix = 1.0;  break;   // SBAS differential: 2.5 m CEP
        default: return 0.0;  
    }

    if (gps_readings->num_sats < config->sats_min) return 0.0;

    double ramp = (double)(gps_readings->num_sats - config->sats_min) / (config->sats_full - config->sats_min);
    if (ramp > 1.0) ramp = 1.0;
    double w_sats = config->sats_floor + (1.0 - config->sats_floor) * ramp;

    return config->base_alpha * w_sats * w_fix;
}