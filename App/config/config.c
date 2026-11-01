#include "config.h"

const GenericPIDConfig altitude_controller_configs = {
    .kP = 0, 
    .kI = 0, 
    .kD = 0
}; 


// TODO: tune these values, these are copied from v1
const double control_loop_dt = 0.020;  // 50 Hz control loop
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
    // TODO: recharacterize these values, they are from v1 core.c kalman_conf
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
    .r_N = { 0, 1, 0 }   // x up, y true north, z west
}; 

const EkfPredictConfig ekf_predict_config = {
    .config = &kalman_conf,
    .chars = &vehicle_chars,
    .dt = control_loop_dt   // thread_idx 1 period (33 ms, stm_main.c thread_30hz)
};

const KalmanAltimConfig kalman_altim_config = {
    .config = &kalman_conf
};

const AltLpfConfig baro_lpf_config = {
    .alpha = 0.17, 
    .alt_type = BAROMETER  
};

const AltLpfConfig tof_lpf_config = {
    .alpha = 0.49, //TODO tune (this number from claude, redo them later)
    .alt_type = TOF
};


const ImuLpfConfig imu_lpf_config = {
    .accel_alpha = 0.61,
    .gyro_alpha = 0.13
};

const GpsLpfConfig gps_lpf_config = {
    .config = &kalman_conf,
    .min_fix_quality = 0,
    .min_sats = 0, 
    .alpha = 0
};

// TODO: update ASAP
const MagnLpfConfig magn_lpf_config = {
    .alpha = 0
};