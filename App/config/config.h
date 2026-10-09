#ifndef __CONFIG_H__
#define __CONFIG_H__
#include "kalman_accel.h"
#include "kalman_gps.h"
#include "kalman_magn.h"
#include "alg_generic_pid_update.h"

extern const GenericPIDConfig altitude_controller_configs; 

extern const struct system_characteristics vehicle_chars;
extern const kalman_config kalman_conf;
extern const double kalman_initial_cov_diag[9];
extern const KalmanAccelConfig kalman_accel_config;
extern const KalmanGpsConfig kalman_gps_config;
extern const KalmanMagnConfig kalman_magn_config;

#endif
