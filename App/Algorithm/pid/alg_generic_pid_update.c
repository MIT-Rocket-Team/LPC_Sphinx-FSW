#include "alg_generic_pid_update.h"
#include <stddef.h>


void generic_pid_update_init(Algorithm* alg, GenericPIDConfig* config, GenericPIDParams* params) {
    alg->start = generic_pid_update_start; 
    alg->loop = generic_pid_update_loop; 
    alg->stop = generic_pid_update_stop; 
    alg->context = NULL; 
    alg->configs = config; 
    alg->params = params; 
    alg->thread_idx = 1; // TODO: change up thread idx
}

void generic_pid_update_start(Algorithm *self, PlatformRuntime *runtime) {
    // TODO: @ethanlai fill out
}

void generic_pid_update_loop(Algorithm *self, PlatformRuntime *runtime) {
    // TODO: @ethanlai fill out
}

void generic_pid_update_stop(Algorithm *self, PlatformRuntime *runtime) {
    // TODO: @ethanlai fill out
}