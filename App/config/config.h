#ifndef __CONFIG_H__
#define __CONFIG_H__
#include "ekf_update_accel.h"
#include "ekf_update_gps.h"
#include "ekf_update_magn.h"
#include "alg_generic_pid_update.h"
#include "ekf_update_alt.h"
#include "ekf_predict.h"
#include "read_alt.h"
#include "read_imu.h"

extern const GenericPIDConfig altitude_controller_configs; 

extern const struct system_characteristics vehicle_chars;
extern const kalman_config kalman_conf;
extern const double kalman_initial_cov_diag[9];
extern const KalmanAccelConfig kalman_accel_config;
extern const KalmanGpsConfig kalman_gps_config;
extern const KalmanMagnConfig kalman_magn_config;
extern const KalmanAltimConfig kalman_altim_config;
extern const EkfPredictConfig ekf_predict_config;
extern const AltLpfConfig alt_lpf_config;
extern const ImuLpfConfig imu_lpf_config;
extern const ImuReadings imu_readings;

#endif
