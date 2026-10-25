#ifndef __SPHINX_IO_H__
#define __SPHINX_IO_H__

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <sphinx_data.h>

// all io declarations, struct of function pointers for the platform runtime to use
typedef struct {
    int8_t (*radio_init)(); // TODO: Match parametrs and run type to function in driver
    void (*radio_transmit)(RadioHead* radio, uint8_t* data, uint16_t len); // TODO: Fix Error
    void (*radio_receive)(RadioHead* radio, uint8_t* data, uint16_t len); // TODO: Fix Error

    // Define function pointer here for other health check stuff, placeholders for now
    int8_t (*health_check_power_supply_voltage)(FC_Health* health); 
    int8_t (*health_check_servo_voltage)(FC_Health* health); 
    int8_t (*health_check_logic_voltage)(FC_Health* health); 
    int8_t (*health_check_overview)(FC_Health* health); 

    int8_t (*health_check_temp)(FC_Health* health); // RadioGetHealth function in driver

    int8_t (*altimeter_init)();
    int8_t (*altimeter_read)(AltimeterReadings* readings); 

    int8_t (*altimeter_tof_init)(); 
    int8_t (*altimeter_tof_read)(AltimeterReadings* readings); 

    int8_t (*sd_init)(); 
    int8_t (*sd_write)(char* str); 
    
} SphinxIO; 

void sphinx_io_init(SphinxIO *sphinx_io_inst); 

#endif