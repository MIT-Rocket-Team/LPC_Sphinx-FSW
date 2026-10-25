#include "read_imu.h"
#include "platform_runtime.h"
#include "sphinx_io.h"
#include "lpf.h"

void imu_read_init(Algorithm* alg, ImuReadings* imu_readings, const ImuLpfConfig* config, ImuLpfState* state) {
    alg->start = imu_read_start; 
    alg->loop = imu_read_loop; 
    alg->stop = imu_read_stop;

    alg->context = state; 
    alg->configs = config; 
    alg->params = imu_readings;

    alg->thread_idx = 1;
}

void imu_read_start(Algorithm *self, PlatformRuntime *runtime) {}

void imu_read_loop(Algorithm *self, PlatformRuntime *runtime) {
    ImuReadings* imu = (ImuReadings*)self->params;
    const ImuLpfConfig *config = (const ImuLpfConfig *)self->configs;
    ImuLpfState *state = (ImuLpfState *)self->context;
    if (imu == NULL || runtime->io->imu_read == NULL) return;

    // indicate new reading if the platform produced one
    if (runtime->io->imu_read(imu) == 0) {
        imu->available = true;
    }

    for (int i = 0; i < 3; i++){
        if (!state->initialized) {
            // if not initialized, start the filter at the real value
            state->accel_filtered[i] = imu->accel_mg[i];
            state->gyro_filtered[i]  = imu->gyro_mdps[i];
        }
        else {
            state->accel_filtered[i] = lpf(state->accel_filtered[i], imu->accel_mg[i],  config->accel_alpha);
            state->gyro_filtered[i]  = lpf(state->gyro_filtered[i],  imu->gyro_mdps[i], config->gyro_alpha); 
        }
        imu->accel_filtered_mg[i]  = state->accel_filtered[i];
        imu->gyro_filtered_mdps[i] = state->gyro_filtered[i];
    }
    state->initialized = true;
    imu->available = true;
}

void imu_read_stop(Algorithm *self, PlatformRuntime *runtime) {}