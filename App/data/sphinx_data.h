#ifndef __SPHINX_DATA_H__
#define __SPHINX_DATA_H__

#include <stdbool.h>
#include <stdint.h>
#include "drivers.h"

// new vehicle state which was State in pid.h
typedef struct {
    double px, py, pz; // position
    double vx, vy, vz; // velocity
    double qw, qx, qy, qz; // quaternion
} VehicleState;

// sensor structs
typedef struct {
    double altitude_meters; 
    double altitude_tof_meters; 
    bool altitude_available; 
    bool altitude_tof_available; // TODO: make sure to check this before incorporating into kalman filter
} AltimeterReadings; 

typedef struct {
    int32_t accel_mg[3];     // LSM6DSO accel (milli-g), body frame
    int32_t gyro_mdps[3];    // LSM6DSO gyro (millideg/s), body frame
    // bool accel_fresh;     // TODO: add this back in when we have a way to check if the IMU has new data
    // bool gyro_fresh;
} ImuReadings;

typedef struct {
    double north_m;          // metres north of the origin (computed by the GPS reader)
    double east_m;           // metres east of the origin
    uint8_t fix_quality;     // NMEA GGA field 6: 0 = no fix, 1 = GPS, 2 = DGPS, 4 = RTK fixed, 5 = RTK float
    uint8_t num_sats;
    double hdop;
    // bool fresh;              // TODO: add this back in when we have a way to check if the GPS has new data

} GpsReadings;

typedef struct {
    int16_t magn_mg[3];  // body frame, milli-gauss
} MagnReadings;

typedef struct {

    VehicleState *state_est;  // estimate, written by the EKF
    VehicleState *state_ref;  // setpoint, read by the controllers

    ImuReadings *imu_readings; // IMU readings, read by the EKF
    struct control_output *controller_output; // control output, read by the EKF
    GpsReadings *gps_readings; // GPS readings, read by the EKF
    MagnReadings *magn_readings; //magnetometer readings
    AltimeterReadings *raw_alti_readings; // Altimiter readings

} SphinxData; 


extern SphinxData sphinx_data; 

#endif