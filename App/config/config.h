#ifndef __CONFIG_H__
#define __CONFIG_H__

#include <alg_generic_pid_update.h>
#include "ekf_update_accel.h"
#include "ekf_update_gps.h"
#include "ekf_update_magn.h"
#include "alg_generic_pid_update.h"
#include "ekf_update_alt.h"
#include "ekf_predict.h"
#include "read_alt.h"
#include "read_imu.h"
#include "read_gps.h"
#include "read_magn.h"
#include "tvc_steering.h"
#include "landing_detect.h"
#include "target_detect.h"

extern const PID_config altitude_controller_configs;

extern const system_characteristics vehicle_chars;
extern const kalman_config kalman_conf;
extern const double kalman_initial_cov_diag[9];

//kalman configs
extern const KalmanAccelConfig kalman_accel_config;
extern const KalmanGpsConfig kalman_gps_config;
extern const KalmanMagnConfig kalman_magn_config;
extern const KalmanAltimConfig kalman_altim_config;
extern const EkfPredictConfig ekf_predict_config;
extern const KalmanAccelConfig kalman_accel_ground_config;
extern const EkfPredictConfig ekf_predict_ground_config;

// pid configs
extern const PID_config alt_ascent_config;
extern const PID_config alt_hover_config;
extern const PID_config alt_primary_descent_config;
extern const PID_config alt_terminal_descent_config;
extern const PID_config alt_landing_config;

extern const PID_config y_pos_config;
extern const PID_config z_pos_config;
extern const PID_config y_tilt_config;
extern const PID_config z_tilt_config;
extern const PID_config roll_config;

//lpf configs
extern const AltLpfConfig baro_lpf_config;
extern const AltLpfConfig tof_lpf_config;
extern const ImuLpfConfig imu_lpf_config;
extern const GpsLpfConfig gps_lpf_config;
extern const MagnLpfConfig magn_lpf_config;

//actuator configs
extern const system_characteristics prop_config;
extern const system_characteristics thrust_scaling_config;
extern const system_characteristics prop_one_test_config;
extern const system_characteristics prop_two_test_config;
extern const TvcSteeringConfig tvc_config; 
extern const TvcSteeringConfig tvc_config_y;
extern const TvcSteeringConfig tvc_config_z;


#define SERVO_N 32
extern double Y_servo[SERVO_N];
extern double Y_angle[SERVO_N];
extern double Z_servo[SERVO_N];
extern double Z_angle[SERVO_N];

//state transition constants
extern const double ascent_max_time;
extern const double hover_max_time;

extern const double terminal_descent_start_alt;
extern const double landing_start_alt;

extern const double r_yz_err_thresh;
extern const double x_axis_eigang_err_thresh;

// flight status detectors (App/Algorithm/flight_status)
extern const TargetDetectConfig target_detect_config;
extern const LandingDetectConfig landing_detect_config;
#endif
