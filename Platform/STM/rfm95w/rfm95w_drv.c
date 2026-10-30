#include "rfm95w.h"
#include "rfm95w_drv.h"
#include <sphinx_io.h>
#include <stdint.h>

int8_t rfm95w_calibrate()
{

    FC_Health readings = {0}; 


    return 0;
}


int8_t RadioConfig(/* RX/TX MODE, PINS, FREQUENCY */) { // TODO: Configure properly, will have to figure out how to set up four radio structure

    int8_t status; 
    HAL_Delay(100);
    status = rfm95w_init(&rfm95w_io); 

    if (status == RFM95W_OK) {

        return rfm95w_calibrate(); 
    } else {
        return status; 
    }
}


void RadioGetTemp(FC_Health* health){
    health->power_board_core_temp = rfm95w_read_temp();
} 

void RadioTransmit(sensor_data_telemetry* packaged_data) {
    RF95_Radio* radio = &rfm95w_io.radio; // TODO: assign correct radio
    //Fill in code to turn packaged data into stuff RF95 will understand
    RF95_send(radio, &(packaged_data->core_temp), sizeof(packaged_data->core_temp)); 
}

void RadioReceive(uint8_t* data, uint16_t len) {
    RF95_receive(radio, uint8_t* data); 
}