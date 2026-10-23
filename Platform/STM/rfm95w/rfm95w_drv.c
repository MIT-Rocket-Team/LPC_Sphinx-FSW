#include "rfm95w_drv.h"
#include "rfm95w.h"
#include "sphinx_io.h"
#include <stdint.h>

int8_t rfm95w_calibrate()
{
    double altitude_sum = 0.0;

    FC_Health readings = {0}; 


    return 0;
}


int8_t rfm95w_config() {

    int8_t status; 
    HAL_Delay(100);
    status = rfm95w_init(&rfm95w_io); 

    if (status == RFM95W_OK) {

        return rfm95w_calibrate(); 
    } else {
        return status; 
    }
}



int8_t rfm95w_read_altitude(FC_Health* readings) {
    int8_t status = rfm95w_get_sensor_data(&rfm95w_sensor_data, &rfm95w_osr_odr_config, &rfm95w_io);
    
    if (status != 0) return status; 
    // convert pressure and temperature -> altitude
    // this code uses the hypsometric formula
    // rfm95w_altitude = (
    //     (pow(
    //         (101325.0 / rfm95w_sensor_data.pressure),
    //         0.1902
    //     )-1)
    //     * (rfm95w_sensor_data.temperature + 273.15)
    // ) / 0.0065;
    

    readings->power_board_core_temp = 0; 
    return 0; 
}
