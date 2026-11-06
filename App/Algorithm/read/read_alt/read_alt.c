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

void alt_read_init(Algorithm* alg, AltimeterReadings* params, const AltLpfConfig* config, AltLpfState* state) {
    alg->start = alt_read_start; 
    alg->loop = alt_read_loop; 
    alg->stop = alt_read_stop;
    alg->context = state; 
    alg->params = params; 
    alg->configs = config;
    alg->thread_idx = 1; 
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
    AltimeterReadings *alt = (const AltimeterReadings *)self->params;

    int8_t read = (config->type) ? runtime->io->tof_read : runtime->io->baro_read;
    int8_t read_alt = (config->type) ? runtime->io->tof_read(alt): runtime->io->baro_read(alt);
    
    if (read && read_alt == 0){
        state->filtered = alt->altitude_meters;
        state->initialized = true;
    }
    else{
        state->filtered = lpf(state->filtered, alt->altitude_meters, config->alpha);
    }
    alt->altitude_filtered_m = state->filtered;
    alt->available = true;
    //tof altimeter not filtered for now, will implement when tof kalman filter is implemented
    // if (runtime->io->altimeter_tof_read && runtime->io->altimeter_tof_read(tof) == 0) 
    //    tof->available = true;
    
    // #ifdef FREERTOS_ENABLED
    //     // osMutexRelease(sphinx_sensors.data_rw_lock); 
    // #endif
}

void alt_read_stop(Algorithm *self, PlatformRuntime *runtime) {}