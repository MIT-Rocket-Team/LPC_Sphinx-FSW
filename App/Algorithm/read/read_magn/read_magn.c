#include "read_magn.h"
#include "platform_runtime.h"
#include "sphinx_io.h"
#include "lpf.h"

void magn_read_init(Algorithm* alg, const MagnReadParams* params, const MagnLpfConfig* config, MagnLpfState* state) {
    alg->start = magn_read_start;
    alg->loop  = magn_read_loop;
    alg->stop  = magn_read_stop;

    alg->context = state;
    alg->configs = config;
    alg->params  = params;

    alg->thread_idx = 1; // TODO: thread idx may be changed (depends on this sensor's data rate)
}

void magn_read_start(Algorithm *self, PlatformRuntime *runtime) {}

void magn_read_loop(Algorithm *self, PlatformRuntime *runtime) {
    const MagnLpfConfig *config = (const MagnLpfConfig *)self->configs;
    MagnLpfState *state = (MagnLpfState *)self->context;
    const MagnReadParams *params = (const MagnReadParams *)self->params;
    if (params == NULL || runtime->io->magn_read == NULL) return;
    MagnReadings *magn = params->readings;
    const MagnCalibrate *biases = params->biases;

    // read w new value
    if (runtime->io->magn_read(magn) != 0) return;

    for (int i = 0; i < 3; i++) { // TODO: maybe change this because linear LPF may not work, instead convert to a quaternion and use attitude_update in estimator.c
        if (!state->initialized) {
            state->magn_filtered[i] = magn->magn_mg[i] - biases->magn_bias[i]; 
        } else {
            state->magn_filtered[i] = lpf(state->magn_filtered[i], magn->magn_mg[i] - biases->magn_bias[i], config->alpha); // TODO: what do we do abt scale
        }
        magn->magn_filtered_mg[i] = state->magn_filtered[i];
    }
    state->initialized = true;
    magn->available = true;
}

void magn_read_stop(Algorithm *self, PlatformRuntime *runtime) {}