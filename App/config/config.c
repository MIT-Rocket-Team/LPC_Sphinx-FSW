#include "config.h"
#include "sphinx_data.h"

//pid setup
//dt for PID control and EKF predict: both run on THREAD_50HZ on every platform
//(the host build emulates the STM thread rates on sim time)
const double controller_dt = 1.0 / 50.0;

//alt configs
//TODO: update values for each state
const PID_config alt_ascent_config = {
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

const PID_config alt_hover_config = {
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

const PID_config alt_primary_descent_config = {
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

const PID_config alt_terminal_descent_config = {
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

const PID_config alt_landing_config = {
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

const PID_config y_tilt_config = {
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

const PID_config z_tilt_config = {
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

const PID_config roll_config = {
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
const PID_config y_pos_config = {
    .kP = 0.0,
    .kI = 0.0,
    .kD = 0.0,
    .tau = 0.1,
    .tau_d = 0.0005,
    .output_min = -.1745,
    .output_max = .1745,
    .tilt_L = 0.0,
    .dt = controller_dt,
};

const PID_config z_pos_config = {
    .kP = 0.0,
    .kI = 0.0,
    .kD = 0.0,
    .tau = 0.1,
    .tau_d = 0.0005,
    .output_min = -.1745,
    .output_max = 0.1745,
    .tilt_L = 0.0,
    .dt = controller_dt,
};

// const PID_config altitude_controller_configs = {
//     .kP = 0,
//     .kI = 0,
//     .kD = 0
// };

// Servo values (from old drivers.c)
double Y_servo[SERVO_N] = {
99,99,99,99,99,99,99,99,96,93,90,87,85,102,103,105,
106,107,108,99,99,89,93,95,101,103,109,104,102,100,93,90};

double Y_angle[SERVO_N] = {
1,1,1,2,1,1,2,2,-1,-4,-7,-10,-12,4,6,8,
9,10,11,1,8,-8,-5,-3,3,6,15,9,7,4,-5,-8};

double Z_servo[SERVO_N] = {
107,110,113,116,103,99,96,93,107,107,107,107,107,107,107,107,
107,107,107,109,112,97,101,103,109,112,97,99,102,104,110,112};

double Z_angle[SERVO_N] = {
0,5,9,13,-2,-6,-9,-11,0,1,1,3,2,1,1,1,
1,1,2,3,1,-8,-6,-4,3,7,-8,-7,-5,-2,4,10};

// TODO: tune these values, these are copied from v1
// IMU Constants
const system_characteristics vehicle_chars = {
    .c = 1.12, 
    .kt = 2.28e-5, 
    .ktheta = 5.51e-7, 
    .m = 1.029655
};

// EKF noise (sensor values from v1 core.c kalman_conf)
const kalman_config kalman_conf = {
    // TODO: tune. must be non-zero or P never grows
    // order: px py pz vx vy vz phi_x phi_y phi_z
    .process_noise_cov = {
        1e-8,0,0,0,0,0,0,0,0,
        0,1e-8,0,0,0,0,0,0,0,
        0,0,1e-8,0,0,0,0,0,0,
        0,0,0,1e-5,0,0,0,0,0,
        0,0,0,0,1e-6,0,0,0,0,
        0,0,0,0,0,1e-6,0,0,0,
        0,0,0,0,0,0,1e-7,0,0,
        0,0,0,0,0,0,0,1e-7,0,
        0,0,0,0,0,0,0,0,1e-7
    },
    // TODO: recharacterize these values, they are from v1 core.c kalman_conf
    .accel_cov = { 1, 0, 0,   0, 1, 0,   0, 0, 1 },   // large: commanded-thrust prediction makes this update tilt the estimate in flight
    .magn_cov  = { 7e-5, 0, 0,   0, 1.5e-5, 0, 0, 0, 1.5e-5 },
    .gps_cov   = { 1.35e-2, 0,   0, 1.35e-2 },
    .altim_cov = { 1.35e-2 },
};

const double kalman_initial_cov_diag[9] = { 10, 10, 10, 1e-3, 1e-3, 1e-3, 1e-5, 1e-5, 1e-5 };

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

const EkfPredictConfig ekf_predict_config  = { 
    .config = &kalman_conf,
    .chars = &vehicle_chars, 
    .dt = controller_dt, 
    .on_pad = false };

const EkfPredictConfig ekf_predict_ground_config = { 
    .config = &kalman_conf, 
    .chars = &vehicle_chars, 
    .dt = controller_dt, 
    .on_pad = true  };

const KalmanAccelConfig kalman_accel_config = { 
    .config = &kalman_conf, 
    .chars = &vehicle_chars, 
    .on_pad = false };

const KalmanAccelConfig kalman_accel_ground_config = { 
    .config = &kalman_conf, 
    .chars = &vehicle_chars, 
    .on_pad = true  };

const KalmanAltimConfig kalman_altim_config = {
    .config = &kalman_conf
};

const AltLpfConfig baro_lpf_config = {
    .alpha = 1.0,
    .alt_type = BAROMETER  
};

const AltLpfConfig tof_lpf_config = {
    .alpha = 1.0, //TODO tune (this number from claude, redo them later)
    .alt_type = TOF
};


const ImuLpfConfig imu_lpf_config = {
    .accel_alpha = 1.0,
    .gyro_alpha = 1.0
};

const GpsLpfConfig gps_lpf_config = {
    .config = &kalman_conf,
    .base_alpha = 1.0,    // TODO: tune
    .sats_min = 4,         // minimum for a 3D position
    .sats_full = 10,       // tune
    .sats_floor = 0.25     // tune
};

// TODO: update ASAP
const MagnLpfConfig magn_lpf_config = {
    .alpha = 1,//1
};

const system_characteristics prop_config = {
    .c = 1.12, 
    .kt = 2.28e-5, 
    .ktheta = 5.51e-7,
    .m = 1.029655 //in kg
};

const system_characteristics thrust_scaling_config = {
    .c = 1.12, 
    .kt = 2.28e-5, 
    .ktheta = 5.51e-7,
    .m = 1.029655 //in kg
};

const TvcSteeringConfig tvc_config = {
    .y_zero = FALSE, 
    .z_zero = FALSE
};

const TvcSteeringConfig tvc_config_y = {
    .y_zero = FALSE,
    .z_zero = TRUE
};

const TvcSteeringConfig tvc_config_z = {
    .y_zero = TRUE,
    .z_zero = FALSE
};

const system_characteristics prop_one_test_config = {
    .c = 0, 
    .kt = 2.28e-5, 
    .ktheta = 5.51e-7,
    .m = 1.029655 //in kg
};

const system_characteristics prop_two_test_config = {
    .c = 1, 
    .kt = 2.28e-5, 
    .ktheta = 5.51e-7,
    .m = 1.029655 //in kg
};

//STATE TRANSITION CONSTS
const double ascent_max_time = 5000; //TODO: update these numbers
const double hover_max_time = 10000;

const double terminal_descent_start_alt = 10; //TODO: update these numbers
const double landing_start_alt = 1;

const double r_yz_err_thresh = 1; //TODO: update these numbers (ask ethan lai?)
const double x_axis_eigang_err_thresh = 15; // (in degrees)

// FLIGHT STATUS DETECTORS (set target_achieved_flag and landing_successful_flag)
// TODO: tune these in sim
const TargetDetectConfig target_detect_config = {
    .pos_tol_m = 0.3,      // in meters
    .vel_tol_mps = 0.2,    // in m/s
    .hold_ms = 2000        // in ms
};

const LandingDetectConfig landing_detect_config = {
    .max_alt_m = 0.15,     // in meters
    .max_speed_mps = 0.2,  // in m/s
    .accel_tol_g = 0.1,    // in g
    .hold_ms = 1000        // in ms
};
