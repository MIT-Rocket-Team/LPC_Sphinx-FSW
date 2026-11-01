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

    alg->thread_idx = 1; // TODO: thread idx may be changed (depends on this sensor's data rate)
}

// TODO: update alpha dynamically based on GPS update rate and desired cutoff frequency
void gps_read_start(Algorithm *self, PlatformRuntime *runtime) {}

void gps_read_loop(Algorithm *self, PlatformRuntime *runtime) {
    GpsReadings *gps = (GpsReadings *)self->params;
    const GpsLpfConfig *config = (const GpsLpfConfig *)self->configs;
    GpsLpfState *state = (GpsLpfState *)self->context;
    if (gps == NULL || runtime->io->gps_read == NULL) return;

    // read w new value
    if (runtime->io->gps_read(gps) != 0) return;

    if (!state->initialized) {
        state->north_filtered_m = gps->north_m;
        state->east_filtered_m = gps->east_m;
    } else {
        state->north_filtered_m = lpf(state->north_filtered_m, gps->north_m, config->alpha);
        state->east_filtered_m = lpf(state->east_filtered_m, gps->east_m, config->alpha);
    }
    gps->north_filtered_m = state->north_filtered_m;
    gps->east_filtered_m = state->east_filtered_m;

    state->initialized = true;
    gps->available = true;
}

void gps_read_stop(Algorithm *self, PlatformRuntime *runtime) {}