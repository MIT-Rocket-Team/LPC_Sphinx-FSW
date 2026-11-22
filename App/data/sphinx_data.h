#ifndef __SPHINX_DATA_H__
#define __SPHINX_DATA_H__

#include <stdbool.h>
#include <stdint.h>

// Data on specific internal readings on how the board is functioning
typedef struct {
    double power_board_core_temp;
    double power_supply_voltage;
    double servo_voltage;
    double logic_voltage;
    uint8_t overview;    // overview = 8-bit health indicator: GPS RTK BMP TOF LSM LIS BNO AUX
    uint8_t count;
} FC_Health; 


// new vehicle state which was State in pid.h
typedef struct {
    double px, py, pz; // position
    double vx, vy, vz; // velocity
    double qw, qx, qy, qz; // quaternion
} VehicleState;

// sensor structs

// ALTIMETER
typedef struct {
    double altitude_meters; 
    double altitude_filtered_m;
    bool available; 
} AltimeterReadings; 

typedef struct {
    double alt_bias;
    double num_packets;
} AltCalibrate;


// IMU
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


// GPS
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

// MAGNETOMETER
typedef struct {
    double magn_mg[3];  // body frame, milli-gauss
    double magn_filtered_mg[3]; // after LPF
    bool available;
} MagnReadings;

typedef struct {
    double magn_bias[3]; //x, y, zx
    double magn_scale[3];
    double num_packets;
} MagnCalibrate;

// CONTROLLER STRUCTS
typedef struct {
    // computed PID output values
    double thrust;
    double moment;
    double beta_y_rad; // y angle
    double beta_z_rad;  

    uint16_t props_top_pwm; 
    uint16_t props_btm_pwm;
    uint16_t tvc_y_deg; //y servo
    uint16_t tvc_z_deg; 
} control_output; 

typedef struct {
    double c; 
    double kt; 
    double ktheta; 
    double m; 
} system_characteristics; 

typedef struct {
    VehicleState *state_est;  // estimate, written by the EKF
    VehicleState *state_ref;  // setpoint, read by the controllers

    ImuReadings *imu_readings; // IMU readings, read by the EKF
    control_output *controller_output; // control output, read by the EKF
    GpsReadings *gps_readings; // GPS readings, read by the EKF
    FC_Health *fc_health; // FC health readings
    
    MagnReadings *magn_readings; //magnetometer readings
    AltimeterReadings *baro_readings;  // pressure altimeter
    AltimeterReadings *tof_readings;   // time-of-flight altimeter

    bool target_achieved_flag;        //TODO: set this (by checking if we've gotten within a certain distance of target for a certain time?)
    bool landing_successful_flag;     //TODO: set this 

} SphinxData; 


extern SphinxData sphinx_data; 



// Telemetry readout
typedef struct {
    // sensor data
    int16_t altitude_bmp;	// altitude_bmp = altitude (m) * 10
    int16_t altitude_tof;	// altitude_tof = altitude (mm)
    int16_t gyro_lsm[3];	// gyro_lsm = gyro (millideg/sec) / 70
    int16_t accel_lsm[3];	// accel_lsm = accel (millig) / 0.122
    int16_t mag_lis[3];     // mag_lis = magnetometer (normalized: -1, 1) * 2^10
    int8_t gyro_bno[3];	    // gyro_bno = gyro (degrees)

    // vehicle state
    double px, py, pz; // position
    double vx, vy, vz; // velocity
    double qw, qx, qy, qz; // quaternion

    double lat_cd;		    // lat_cd = latitude (non-RTK)
    double lon_cd;		    // lon_cd = longitude (non-RTK)
    double lat_rtk;		    // lat_rtk = latitude (RTK)
    double lon_rtk;	        // lon_rtk = longitude (RTK)

    double bmp_lpf;         // meters
    double gyro_lpf[3];     // deg / s
    double attitude_lpf[4]; // quaternion

    double thrust; 
    double moment; 
    double beta_y_deg; 
    double beta_z_deg; 

    uint16_t props_top_pwm; // pwm (1000-2500)
    uint16_t props_btm_pwm; // pwm (1000-2500)
    uint16_t tvc_y_deg; // degs
    uint16_t tvc_z_deg; // degs
    
    // telemetry-specific data
    uint8_t core_temp;		    // temp = power board core temp (C) * 255 / 64 TODO: insert proper conversion
    // uint8_t batt_voltage; 	// batt_voltage = battery voltage (V) * 255 / 16
    // uint8_t servo_voltage;	// servo_voltage = servo voltage (V) * 255 / 8
    // uint8_t overview;          // overview = 8-bit health indicator: GPS RTK BMP TOF LSM LIS BNO AUX
    // uint8_t count;
    uint16_t state;

    uint8_t target_achieved_flag;
    uint8_t landing_successful_flag;
} __attribute__((packed)) sensor_data_telemetry;


typedef enum {
    // All states and corresponding byte ID
    NO_OP = 0x00,
    SET_IDLE = 0x01,
    CALIBRATE_IMU = 0x02,
    CALIBRATE_MAGN = 0x03,
    CALIBRATE_TOF = 0x04,
    CALIBRATE_BARO = 0x05,
    CHECKOUT_TVC_POLARITY = 0x06,
    TEST_TVC_SERVO_ONE = 0x07,
    TEST_TVC_SERVO_TWO = 0x08,
    TEST_PROPELLER_ONE = 0x09,
    TEST_PROPELLER_TWO = 0x0A,
    TEST_NAV = 0x0B,
    STARTUP = 0x0C,
    ASCEND = 0x0D,
    HOVER = 0x0E,
    DO_PRIMARY_DESCENT = 0x0F,
    DO_TERMINAL_DESCENT = 0x10,
    LAND = 0x11,
    DO_SYSTEM_SAFE = 0x12,
    ABORT = 0x13,
    DO_EMERGENCY_LANDING = 0x14,
    CALIBRATE_GPS = 0x15, /* Reserved: no GPS-calibration state is defined. */
    NUM_COMMANDS
} FlightCommands;

typedef struct {
    uint8_t command;
    uint8_t command_ack;

} __attribute__((packed)) sphinx_uplink;

#endif
