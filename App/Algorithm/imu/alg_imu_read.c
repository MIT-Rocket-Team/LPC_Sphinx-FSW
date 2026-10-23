#include "alg_imu_read.h"
#include "platform_runtime.h"
#include "sphinx_io.h"

void imu_read_init(Algorithm* alg, ImuReadings* imu_readings) {
    alg->start = imu_read_start; 
    alg->loop = imu_read_loop; 
    alg->stop = imu_read_stop;

    alg->context = NULL; 
    alg->configs = NULL; 
    alg->params = imu_readings;

    alg->thread_idx = 1;
}

void imu_read_start(Algorithm *self, PlatformRuntime *runtime) {}

void imu_read_loop(Algorithm *self, PlatformRuntime *runtime) {
    ImuReadings* imu = (ImuReadings*)self->params;
    if (imu == NULL || runtime->io->imu_read == NULL) return;

    // indicate new reading if the platform produced one
    if (runtime->io->imu_read(imu) == 0) {
        imu->available = true;
    }
}

void imu_read_stop(Algorithm *self, PlatformRuntime *runtime) {}