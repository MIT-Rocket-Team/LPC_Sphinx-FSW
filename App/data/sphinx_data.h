#ifndef __SPHINX_DATA_H__
#define __SPHINX_DATA_H__

#include <stdbool.h>
#include <stdint.h>

// new vehicle state which was State in pid.h
typedef struct {
    double px, py, pz; // position
    double vx, vy, vz; // velocity
    double qw, qx, qy, qz; // quaternion
} VehicleState;

// sensor structs

//ALTIMETER
typedef struct {
    double altitude_meters; 
    double altitude_filtered_m;
    bool available; 
} AltimeterReadings; 

typedef struct {
    double alt_bias;
    double num_packets;
} AltCalibrate;


//IMU
typedef struct {
    double accel_mg[3];     // LSM6DSO accel (milli-g), body frame
    double gyro_mdps[3];    // LSM6DSO gyro (millideg/s), body frame
    double accel_filtered_mg[3];  //after LPF
    double gyro_filtered_mdps[3]; //after LPF
    bool available;
} ImuReadings;

typedef struct {
    double accel_bias[3]; //x, y, z (in that order)
    double gyro_bias[3];
    double num_packets;
} ImuCalibrate;


//GPS
typedef struct {
    double north_m;          // metres north of the origin (computed by the GPS reader)
    double east_m;           // metres east of the origin
    double north_filtered_m; // after LPF
    double east_filtered_m;  // after LPF
    uint8_t fix_quality;     // NMEA GGA field 6: 0 = no fix, 1 = GPS, 2 = DGPS, 4 = RTK fixed, 5 = RTK float
    uint8_t num_sats;
    double hdop;
    bool available;
} GpsReadings;

//MAGNETOMETER
typedef struct {
    int16_t magn_mg[3];  // body frame, milli-gauss
    double magn_filtered_mg[3]; // after LPF
    bool available;
} MagnReadings;

typedef struct {
    double magn_bias[3]; //x, y, zx
    double magn_scale[3];
    double num_packets;
} MagnCalibrate;

// CONTROLLER STRUCTS
typedef struct control_output {
    // computed PID output values
    double thrust;
    double moment;
    double beta_y_rad; 
    double beta_z_rad;  

    uint16_t props_top_pwm; 
    uint16_t props_btm_pwm; 
    uint16_t tvc_y_deg; 
    uint16_t tvc_z_deg; 
} control_output; 

typedef struct system_characteristics {
    double c; 
    double kt; 
    double ktheta; 
    double m; 
} system_characteristics; 

typedef struct {
    VehicleState *state_est;  // estimate, written by the EKF
    VehicleState *state_ref;  // setpoint, read by the controllers

    ImuReadings *imu_readings; // IMU readings, read by the EKF
    struct control_output *controller_output; // control output, read by the EKF
    GpsReadings *gps_readings; // GPS readings, read by the EKF
    MagnReadings *magn_readings; //magnetometer readings
    AltimeterReadings *baro_readings;  // pressure altimeter
    AltimeterReadings *tof_readings;   // time-of-flight altimeter

} SphinxData; 


extern SphinxData sphinx_data; 

#endif