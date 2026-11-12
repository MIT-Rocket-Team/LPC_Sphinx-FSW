#include "read_alt.h"
#include "sphinx_io.h"
#include <platform_runtime.h>
#include "sphinx_data.h"
#include "LinearAlgebra/declareFunctions.h"
#include <time.h>
#include "lpf.h"

#ifdef FREERTOS_ENABLED
#include "FreeRTOS.h"
#endif

void alt_read_init(Algorithm* alg, const AltReadParams* params, const AltLpfConfig* config, AltLpfState* state) {
    alg->start = alt_read_start; 
    alg->loop = alt_read_loop; 
    alg->stop = alt_read_stop;
    alg->context = state; 
    alg->params = params; 
    alg->configs = config;
    alg->thread_idx = THREAD_30HZ; // TODO: thread idx may be changed (depends on this sensor's data rate)
}

void alt_read_start(Algorithm *self, PlatformRuntime *runtime) {}

void alt_read_loop(Algorithm *self, PlatformRuntime *runtime) {
    // #ifdef FREERTOS_ENABLED
    //     // don't wait longer than the thread loop time
    //     // osMutexAcquire(sphinx_sensors.data_rw_lock, pdMS_TO_TICKS(10)); 
    // #endif
    // TODO: may need to separate if they have separate timings
    const AltLpfConfig *config = self->configs;
    AltLpfState *state = self->context;
    const AltReadParams *params = (const AltReadParams *)self->params;
    if (params == NULL) return;
    AltimeterReadings *alt = params->readings;
    const AltCalibrate *biases = params->biases;

    int8_t (*read_fn)(AltimeterReadings*) = (config->alt_type == TOF) ? runtime->io->tof_read : runtime->io->baro_read;
    
    if (alt == NULL || read_fn == NULL) return;
    if (read_fn(alt) != 0) return;          // no new sample: change nothing
    if((config->alt_type == TOF) && alt->altitude_meters == -1) return; // TOF sensor returns -1 sometimes, ignore

    double sample = alt->altitude_meters - biases->alt_bias;
    if (!state->initialized) {
        state->filtered = sample;
        state->initialized = true;
    } else {
        state->filtered = lpf(state->filtered, sample, config->alpha);
    }
    alt->altitude_filtered_m = state->filtered;
    alt->available = true;                   // only after a real new sample
}

void alt_read_stop(Algorithm *self, PlatformRuntime *runtime) {}