#include "ekf_update_alt.h"
#include "kalman_utils.h"
#include "sphinx_data.h"
#include "platform_runtime.h"


void altim_read_init(Algorithm* alg, kalman_state* state,  const KalmanAltimConfig* altim_config, struct control_output* controller_output) {
    alg->start = altim_read_start; 
    alg->loop = altim_read_loop; 
    alg->stop = altim_read_stop;
    // control_output* controller_output, struct system_characteristics* chars
    alg->configs = altim_config;
    alg->context = state;
    alg->params = controller_output;

    alg->thread_idx = 1; 
}

void altim_read_start(Algorithm *self, PlatformRuntime *runtime) {}
void altim_read_loop(Algorithm *self, PlatformRuntime *runtime) {}
void altim_read_stop(Algorithm *self, PlatformRuntime *runtime) {}




