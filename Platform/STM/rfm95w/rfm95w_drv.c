#include "rfm95w_drv.h"
#include "rfm95w.h"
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


int8_t RadioGetTemp(FC_Health* health){
    health->power_board_core_temp = rfm95w_read_temp();
} 

void RadioTransmit(Radio* radio, uint8_t* data, uint16_t len) {
    RF95_send(Radio* radio, uint8_t* data, uint16_t len); 
}

void RadioReceive(Radio* radio, uint8_t* data) {
    RF95_receive(Radio* radio, uint8_t* data); 
}