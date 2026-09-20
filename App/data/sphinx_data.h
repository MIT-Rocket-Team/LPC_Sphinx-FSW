#ifndef __SPHINX_DATA_H__
#define __SPHINX_DATA_H__

#include <stdbool.h>
#include <stdint.h>

// sensor structs
typedef struct {
    double altitude_meters; 
    double altitude_tof_meters; 
    bool altitude_available; 
    bool altitude_tof_available; // TODO: make sure to check this before incorporating into kalman filter
} AltimeterReadings; 

typedef struct {
    double mag_x_gauss;
    double mag_y_gauss; 
    double mag_z_gauss; 
    bool mag_available; 
} MagnetometerReadings; 

typedef struct {
    AltimeterReadings *raw_alti_readings; 
    MagnetometerReadings *raw_mag_readings; 
} SphinxData; 

extern SphinxData sphinx_data; 

#endif
