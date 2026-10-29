#include "ekf_predict.h"
#include "platform_runtime.h"

#define MDPS_TO_RADS (1e-3 * 3.14159265358979323846 / 180.0)   // millideg/s -> rad/s

void ekf_predict_init(Algorithm *alg, kalman_state *state, const EkfPredictConfig *config, const EkfPredictParams *params) {
    alg->start = ekf_predict_start;
    alg->loop = ekf_predict_loop;
    alg->stop = ekf_predict_stop;

    alg->configs = config;
    alg->context = state;
    alg->params = params;

    alg->thread_idx = 1;
}

void ekf_predict_start(Algorithm *self, PlatformRuntime *runtime) {}

void ekf_predict_loop(Algorithm *self, PlatformRuntime *runtime) {
    const EkfPredictConfig *config = (const EkfPredictConfig *)self->configs;
    kalman_state *state = (kalman_state *)self->context;
    const EkfPredictParams *params = (const EkfPredictParams *)self->params;

    double omega[3] = {
        params->imu_readings->gyro_mdps[0] * MDPS_TO_RADS,
        params->imu_readings->gyro_mdps[1] * MDPS_TO_RADS,
        params->imu_readings->gyro_mdps[2] * MDPS_TO_RADS,
    };

    static struct control_output no_thrust = {0};
    struct control_output *controller_output = params->controller_output ? params->controller_output : &no_thrust;

    step_kalman_predict((kalman_config *)config->config, state, controller_output, (struct system_characteristics *)config->chars, omega, config->dt);
}

void ekf_predict_stop(Algorithm *self, PlatformRuntime *runtime) {}