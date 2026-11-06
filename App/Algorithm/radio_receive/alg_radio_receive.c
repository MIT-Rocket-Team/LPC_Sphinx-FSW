#include "alg_radio_receive.h"
#include <platform_runtime.h>
#include <sphinx_data.h>
#include <sphinx_io.h>
#include <math.h>

void radio_receive_init(Algorithm* alg) {
    alg->start = radio_receive_start; 
    alg->loop = radio_receive_loop; 
    alg->stop = radio_receive_stop;
    // no context, no params 
    alg->context = NULL; 
    alg->params = NULL; 
    alg->thread_idx = 1; 
}

void radio_receive_start(Algorithm *self, PlatformRuntime *runtime) {}

void radio_receive_loop(Algorithm *self, PlatformRuntime *runtime) {
    sensor_data_telemetry telemetry = {0};

    runtime->io->radio_init(); // initialize radio
    runtime->io->radio_transmit(&telemetry);
    runtime->request_transition(runtime->state_machine_ctx, &flight_state)

}

void radio_receive_stop(Algorithm *self, PlatformRuntime *runtime) {}