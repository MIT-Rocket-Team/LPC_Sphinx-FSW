#include "alg_temp_read.h"
#include "platform_runtime.h"
#include "sphinx_io.h"

void alt_read_init(Algorithm* alg) {
    alg->start = alt_read_start; 
    alg->loop = alt_read_loop; 
    alg->stop = alt_read_stop;
    // no context, no params 
    alg->context = NULL; 
    alg->params = NULL; 
    alg->thread_idx = 1; 
}

void alt_read_start(Algorithm *self, PlatformRuntime *runtime) {}

void alt_read_loop(Algorithm *self, PlatformRuntime *runtime) {
    // #ifdef FREERTOS_ENABLED
    //     // don't wait longer than the thread loop time
    //     // osMutexAcquire(sphinx_sensors.data_rw_lock, pdMS_TO_TICKS(10)); 
    // #endif
    // TODO: may need to separate if they have separate timings

    runtime->io->mcu_temp_read(sphinx_data.fc_health); 
    runtime->io->altimeter_tof_read(sphinx_data.raw_alti_readings); 
    
    // #ifdef FREERTOS_ENABLED
    //     // osMutexRelease(sphinx_sensors.data_rw_lock); 
    // #endif
}