#include "rfm95w.h"
#include "rfm95w_drv.h"
#include <sphinx_io.h>
#include <stdint.h>


RF95_Radio radio_receive;
RF95_Radio radio_transmit;

int8_t RadioConfig() { 
    //TODO: Get these from pcb layout/schematic
    //Receive radio config:
    RadioConfigGeneral(&radio_receive, spi, cs_port, cs_pin, &reset_port, reset_pin, mode, frequency, cad_timeout, tx_header_to);
    //Transmit radio config:
    RadioConfigGeneral(&radio_transmit, &spi, &cs_port, cs_pin, &reset_port, reset_pin, mode, frequency, cad_timeout, tx_header_to);
    return 1;
}

int8_t RadioConfigGeneral(RF95_Radio *radio, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin, GPIO_TypeDef *reset_port, 
    uint16_t reset_pin, RHMode mode, RF95_Frequency frequency, uint16_t cad_timeout, char tx_header_to) { 
    *radio = (RF95_Radio){
        .spi = spi,
        .cs_port = cs_port,
        .cs_pin = cs_pin,
        .reset_port = reset_port,
        .reset_pin = reset_pin,
        .mode = mode,
        .frequency = frequency,
        .cad_timeout = cad_timeout,
        .tx_header_to = tx_header_to
    };
    int8_t status; 
    HAL_Delay(100);
    RF95_RadioConfigure(radio); // function in lower rfm95w.c code
    status = RF95_Init(radio); 
    return status; // 0 bad, 1 good
}


void RadioGetTemp(FC_Health* health){
    /* health->power_board_core_temp = rfm95w_read_temp(); */ // older implementation getting ambient temperature from radio chip
} 

//TODO: Write Implementation for transmit and receive functions:

void RadioTransmit(sensor_data_telemetry* packaged_data) {
    //Fill in code to turn packaged data into stuff RF95 will understand
    // RF95_send(radio_receive, &(packaged_data->core_temp), sizeof(packaged_data->core_temp)); 
}

void RadioReceive(uint8_t* data, uint16_t len) {
    // RF95_receive(radio_transmit, data, len);
}