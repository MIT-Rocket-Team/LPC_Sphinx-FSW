#ifndef __HOST_IO_H__
#define __HOST_IO_H__

#include "stdint.h"
#include "sphinx_io.h"
#include "sphinx_data.h"

uint32_t host_time_ms(); 

int8_t altimeter_init(); 
int8_t altimeter_read(AltimeterReadings* readings); 

int8_t altimeter_tof_init(); 
int8_t altimeter_tof_read(AltimeterReadings* readings); 

int8_t imu_init(); 
int8_t imu_read(ImuReadings* readings);

int8_t magn_init(); 
int8_t magn_read(MagnReadings* readings); 

int8_t gps_init(); 
int8_t gps_read(GpsReadings* readings);

int8_t tvc_y_write(uint16_t servo_cmd);
int8_t tvc_z_write(uint16_t servo_cmd);

int8_t pwm_top_write(uint16_t pwm_us);
int8_t pwm_bottom_write(uint16_t pwm_us);

int8_t radio_transmit(sensor_data_telemetry* packaged_data); 
RadioRxStatus radio_receive(sphinx_uplink *uplink_buf);

#endif
