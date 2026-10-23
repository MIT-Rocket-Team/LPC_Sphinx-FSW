#include "alg_temp_read.h"
#include "platform_runtime.h"
#include "sphinx_io.h"

void radio_temp_read_init(Algorithm* alg) {
    alg->start = radio_temp_read_start; 
    alg->loop = radio_temp_read_loop; 
    alg->stop = radio_temp_read_stop;
    // no context, no params 
    alg->context = NULL; 
    alg->params = NULL; 
    alg->thread_idx = 1; 
}

void radio_temp_read_start(Algorithm *self, PlatformRuntime *runtime) {}

void radio_temp_read_loop(Algorithm *self, PlatformRuntime *runtime) {
    // #ifdef FREERTOS_ENABLED
    //     // don't wait longer than the thread loop time
    //     // osMutexAcquire(sphinx_sensors.data_rw_lock, pdMS_TO_TICKS(10)); 
    // #endif
    // TODO: may need to separate if they have separate timings

    runtime->io->radio_mcu_temp_read(sphinx_data.fc_health); 
    
    // #ifdef FREERTOS_ENABLED
    //     // osMutexRelease(sphinx_sensors.data_rw_lock); 
    // #endif
}

void radio_temp_read_stop(Algorithm *self, PlatformRuntime *runtime) {}
