#ifndef __SPHINX_IO_H__
#define __SPHINX_IO_H__

#include <stdbool.h>
#include <stdint.h>
#include "sphinx_data.h"

// all io declarations
typedef struct {

    // IMU readings
    int8_t (*imu_init)(); 
    int8_t (*imu_read)(ImuReadings* readings);

    // Altimeter readings
    int8_t (*baro_init)(); 
    int8_t (*baro_read)(AltimeterReadings* readings); 

    int8_t (*tof_init)(); 
    int8_t (*tof_read)(AltimeterReadings* readings); 

    // Magn Readings
    int8_t (*magn_init)(); 
    int8_t (*magn_read)(MagnReadings* readings); 
    
    // GPS readings
    int8_t (*gps_init)(); 
    int8_t (*gps_read)(GpsReadings* readings);

    int8_t (*sd_init)(); 
    int8_t (*sd_write)(char* str); 

    int8_t (*tvc_y_write)(uint16_t servo_cmd);
    int8_t (*tvc_z_write)(uint16_t servo_cmd);
    
    int8_t (*pwm_top_write)(uint16_t pwm_us);
    int8_t (*pwm_bottom_write)(uint16_t pwm_us);
    
} SphinxIO; 

void sphinx_io_init(SphinxIO *sphinx_io_inst); 

#endif
