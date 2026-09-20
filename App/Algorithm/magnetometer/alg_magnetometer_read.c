#include "alg_magnetometer_read.h"
#include "sphinx_io.h"
#include <platform_runtime.h>
#include "sphinx_data.h"

void mag_read_init(Algorithm* alg) {
    alg->start = mag_read_start;
    alg->loop = mag_read_loop;
    alg->stop = mag_read_stop;
    alg->context = NULL;
    alg->params = NULL;
    alg->thread_idx = 2;
}

void mag_read_start(Algorithm *self, PlatformRuntime *runtime) {}

void mag_read_loop(Algorithm *self, PlatformRuntime *runtime) {
    runtime->io->magnetometer_read(sphinx_data.raw_mag_readings);
}

void mag_read_stop(Algorithm *self, PlatformRuntime *runtime) {}
