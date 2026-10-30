#include "read_magn.h"
#include "platform_runtime.h"
#include "sphinx_io.h"
#include "lpf.h"

void magn_read_init(Algorithm* alg, MagnReadings* magn_readings, const MagnLpfConfig* config, MagnLpfState* state) {
    alg->start = magn_read_start;
    alg->loop  = magn_read_loop;
    alg->stop  = magn_read_stop;

    alg->context = state;
    alg->configs = config;
    alg->params  = magn_readings;

    alg->thread_idx = 1;
}

void magn_read_start(Algorithm *self, PlatformRuntime *runtime) {}

void magn_read_loop(Algorithm *self, PlatformRuntime *runtime) {
    MagnReadings *magn = (MagnReadings *)self->params;
    const MagnLpfConfig *config = (const MagnLpfConfig *)self->configs;
    MagnLpfState *state = (MagnLpfState *)self->context;
    if (magn == NULL || runtime->io->magn_read == NULL) return;

    // read w new value
    if (runtime->io->magn_read(magn) != 0) return;

    for (int i = 0; i < 3; i++) {
        if (!state->initialized) {
            state->magn_filtered[i] = magn->magn_mg[i]; 
        } else {
            state->magn_filtered[i] = lpf(state->magn_filtered[i], magn->magn_mg[i], config->alpha);
        }
        magn->magn_filtered_mg[i] = state->magn_filtered[i];
    }
    state->initialized = true;
    magn->available = true;
}

void magn_read_stop(Algorithm *self, PlatformRuntime *runtime) {}