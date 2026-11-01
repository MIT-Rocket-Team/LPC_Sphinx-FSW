#ifndef __STM_SIM_IO_H__
#define __STM_SIM_IO_H__

#include "stdint.h"
#include "sphinx_io.h"
#include "sphinx_data.h"

int8_t hitl_altimeter_init(); 
int8_t hitl_altimeter_read(AltimeterReadings* readings); 

int8_t hitl_altimeter_tof_init(); 
int8_t hitl_altimeter_tof_read(AltimeterReadings* readings); 

int8_t hitl_imu_init(); 
int8_t hitl_imu_read(ImuReadings* readings);

int8_t hitl_magn_init(); 
int8_t hitl_magn_read(MagnReadings* readings); 

int8_t hitl_gps_init(); 
int8_t hitl_gps_read(GpsReadings* readings);

#endif