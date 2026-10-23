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


int8_t RadioGetHealth(FC_Health* health){
    health->power_board_core_temp = rfm95w_read_temp(); // TODO: Write this function in rfm95w.c: read register 0x3C stuff (FSK shared mode with LoRa)
} 

void RadioTransmit(uint8_t* data, uint16_t len) {
    rfm95w_send(data, len); 
}

void RadioReceive(uint8_t* data, uint16_t len) {
    rfm95w_receive(data, len); 
}