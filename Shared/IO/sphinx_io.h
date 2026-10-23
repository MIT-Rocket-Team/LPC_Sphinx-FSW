#ifndef __SPHINX_IO_H__
#define __SPHINX_IO_H__

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "sphinx_data.h"

// all io declarations
typedef struct {
    int8_t radio_status;
    int8_t (*radio_mcu_temp_read)(FC_Health* temp);

    int8_t (*altimeter_init)(); 
    int8_t (*altimeter_read)(AltimeterReadings* readings); 

    int8_t (*altimeter_tof_init)(); 
    int8_t (*altimeter_tof_read)(AltimeterReadings* readings); 

    int8_t (*sd_init)(); 
    int8_t (*sd_write)(char* str); 
    

    
} SphinxIO; 

void sphinx_io_init(SphinxIO *sphinx_io_inst); 

#endif