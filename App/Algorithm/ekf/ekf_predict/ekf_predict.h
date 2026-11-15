#ifndef __ALG_EKF_PREDICT_H__
#define __ALG_EKF_PREDICT_H__

#include "algorithm.h"
#include "sphinx_data.h"
#include "kalman_utils.h"

typedef struct {
    const kalman_config *config;                  // process_noise_cov
    const system_characteristics *chars;   // mass
    double dt;                                    // seconds between loops (period of the thread it runs on)
    bool on_pad;
} EkfPredictConfig;

typedef struct {
    ImuReadings *imu_readings;                    // gyro rate
    control_output *controller_output;     // thrust / TVC (NULL = zero thrust)
} EkfPredictParams;

void step_kalman_predict(kalman_config* config, kalman_state* state, control_output* controller_output, system_characteristics* chars, const double* omega_k, double dt, bool on_pad);
void init_kalman_state(kalman_state* state_to_init, VehicleState* system_state);

void ekf_predict_init(Algorithm *alg, kalman_state *state, const EkfPredictConfig *config, const EkfPredictParams *params);

void ekf_predict_start(Algorithm *self, PlatformRuntime *runtime);
void ekf_predict_loop(Algorithm *self, PlatformRuntime *runtime);
void ekf_predict_stop(Algorithm *self, PlatformRuntime *runtime);

#endif