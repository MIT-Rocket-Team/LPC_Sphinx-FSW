#include "config.h"

//dt for PID control
const double controller_dt = 1/50;

const PID_config altitude_controller_configs = {
    .kP = 0,
    .kI = 0,
    .kD = 0
};


// TODO: tune these values, these are copied from v1

// IMU Constants
const struct system_characteristics vehicle_chars = {
    .c = 1.12,
    .kt = 2.28e-5,
    .ktheta = 5.51e-7,
    .m = 1.0   // TODO: real mass (kg). must be non-zero: compute_A_known divides by it
};

// EKF noise (sensor values from v1 core.c kalman_conf)
const kalman_config kalman_conf = {
    // TODO: tune. must be non-zero or P never grows
    // order: px py pz vx vy vz phi_x phi_y phi_z
    .process_noise_cov = {
        1e-4,0,0,0,0,0,0,0,0,
        0,1e-4,0,0,0,0,0,0,0,
        0,0,1e-4,0,0,0,0,0,0,
        0,0,0,1e-3,0,0,0,0,0,
        0,0,0,0,1e-3,0,0,0,0,
        0,0,0,0,0,1e-3,0,0,0,
        0,0,0,0,0,0,1e-5,0,0,
        0,0,0,0,0,0,0,1e-5,0,
        0,0,0,0,0,0,0,0,1e-5
    },
    .accel_cov = { 2e-4, 0, 0,   0, 7e-5, 0,   0, 0, 3.6e-4 },
    .magn_cov  = { 7e-5, 0, 0,   0, 1.5e-5, 0, 0, 0, 1.5e-5 },
    .gps_cov   = { 1.35e-2, 0,   0, 1.35e-2 },
    .altim_cov = { 1.35e-2 },
};

const double kalman_initial_cov_diag[9] = { 1, 1, 1, 0.1, 0.1, 0.1, 0.01, 0.01, 0.01 };

const KalmanAccelConfig kalman_accel_config = {
    .config = &kalman_conf,
    .chars = &vehicle_chars
};

// GPS EKF config
const KalmanGpsConfig kalman_gps_config = {
    .config = &kalman_conf
    // .min_fix_quality = 1,   // 1 = standard GPS fix or better
    // .min_sats = 4           // TODO: tune
};

const KalmanMagnConfig kalman_magn_config = {
    .config = &kalman_conf,
    .r_N = { -0.914, 0.395, 0.098 }   // x up, y true north, z west (PLACEHOLDER VALUES REPLACE LATER)
};

const EkfPredictConfig ekf_predict_config = {
    .config = &kalman_conf,
    .chars = &vehicle_chars,
    .dt = 0.033   // thread_idx 1 period (33 ms, stm_main.c thread_30hz)
};

PID_config alt_config = {
    .kP = 10,
    .kI = .4494,
    .kD = 25,
    .tau = .1,
    .tau_d = .0005,
    .output_min = 7.848,
    .output_max = 12.753,
    .tilt_L = 0,
    .dt = controller_dt,
};

PID_config y_tilt_config = {
    .kP = 0.7,
    .kI = 0.5,
    .kD = 0.2,
    .tau = 0.1,
    .tau_d = 0.0005,
    .output_min = -0.1745,
    .output_max = 0.1745,
    .tilt_L = 0.107442,
    .dt = controller_dt,
};

PID_config z_tilt_config = {
    .kP = -0.7,
    .kI = -0.5,
    .kD = -0.2,
    .tau = 0.1,
    .tau_d = 0.0005,
    .output_min = -0.1745,
    .output_max = 0.1745,
    .tilt_L = 0.107442,
    .dt = controller_dt,
};

PID_config roll_config = {
    .kP = 0.00056,
    .kI = 0.0056,
    .kD = 0.056,
    .tau = 0.1,
    .tau_d = 0.0005,
    .output_min = -0.00056,
    .output_max = 0.00056,
    .tilt_L = 0.0,
    .dt = controller_dt,
};

//z and y pos set as 0 for first flight, change later.
PID_config y_pos_config = {
    .kP = 0.0,
    .kI = 0.0,
    .kD = 0.0,
    .tau = 0.0,
    .tau_d = 0.0,
    .output_min = 0.0,
    .output_max = 0.0,
    .tilt_L = 0.0,
    .dt = controller_dt,
};

PID_config z_pos_config = {
    .kP = 0.0,
    .kI = 0.0,
    .kD = 0.0,
    .tau = 0.0,
    .tau_d = 0.0,
    .output_min = 0.0,
    .output_max = 0.0,
    .tilt_L = 0.0,
    .dt = controller_dt,
};
const KalmanAltimConfig kalman_altim_config = {
    .config = &kalman_conf
};

const AltLpfConfig baro_lpf_config = {
    .alpha = 0.49 //TODO tune (these numbers are from claude, redo them later)
};

const AltLpfConfig tof_lpf_config = {
    .alpha = 0.49 //TODO tune (these numbers are from claude, redo them later)
};

const ImuLpfConfig imu_lpf_config = {
    .accel_alpha = 0.66,
    .gyro_alpha = 0.79 //TODO tune
};

const GpsLpfConfig gps_lpf_config = {
    .config = &kalman_conf,
    .min_fix_quality = 0,
    .min_sats = 0, 
    .alpha = 0
};

const MagnLpfConfig magn_lpf_config = {
    .alpha = 0
};
