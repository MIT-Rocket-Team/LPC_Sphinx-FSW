#ifndef __SPHINX_IO_H__
#define __SPHINX_IO_H__

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>


#include <sphinx_data.h>

typedef enum {
    RADIO_RX_OK,
    RADIO_RX_EMPTY,
    RADIO_RX_CRC_ERROR,
    RADIO_RX_TOO_LARGE,
    RADIO_RX_TOO_SMALL,
    RADIO_RX_IO_ERROR
} RadioRxStatus;

// all io declarations, struct of function pointers for the platform runtime to use
typedef struct {
    uint32_t (*get_time_ms)();

    int8_t (*radio_init)(); // TODO: Match parametrs and run type to function in driver
    void (*radio_transmit)(sensor_data_telemetry* packaged_data); // TODO: Fix Error
    RadioRxStatus (*radio_receive)(sphinx_uplink *uplink_buf);

    // Define function pointer here for other health check stuff, placeholders for now
    void (*health_check_power_supply_voltage)(FC_Health* health); 
    int8_t (*health_check_servo_voltage)(FC_Health* health); 
    int8_t (*health_check_logic_voltage)(FC_Health* health); 
    int8_t (*health_check_overview)(FC_Health* health); 

    void (*health_check_temp)(FC_Health* health); // funciton in stm32core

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
