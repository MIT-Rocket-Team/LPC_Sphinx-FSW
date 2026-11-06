#ifndef __ALG_EKF_PREDICT_H__
#define __ALG_EKF_PREDICT_H__

#include "algorithm.h"
#include "kalman.h"
#include "sphinx_data.h"

typedef struct {
    const kalman_config *config;                  // process_noise_cov
    const struct system_characteristics *chars;   // mass
    double dt;                                    // seconds between loops (period of the thread it runs on)
} EkfPredictConfig;

typedef struct {
    ImuReadings *imu_readings;                    // gyro rate
    struct control_output *controller_output;     // thrust / TVC (NULL = zero thrust)
} EkfPredictParams;

void ekf_predict_init(Algorithm *alg, kalman_state *state, const EkfPredictConfig *config, const EkfPredictParams *params);

void ekf_predict_start(Algorithm *self, PlatformRuntime *runtime);
void ekf_predict_loop(Algorithm *self, PlatformRuntime *runtime);
void ekf_predict_stop(Algorithm *self, PlatformRuntime *runtime);

#endif