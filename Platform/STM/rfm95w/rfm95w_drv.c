#include "rfm95w.h"
#include "rfm95w_drv.h"
#include <sphinx_io.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7xx_hal.h>
#include <stm32h750xx.h>

extern SPI_HandleTypeDef hspi1;

RF95_Radio radio_receive;
RF95_Radio radio_transmit;

int8_t RadioConfig() { 
    //TODO: Get these from pcb layout/schematic
    //Receive radio config:
    RadioConfigGeneral(&radio_receive, &hspi1, GPIOE, GPIO_PIN_14, GPIOD, GPIO_PIN_10, RHModeTx, RF95_FREQUENCY_868_MHZ, 0, '0');
    RadioConfigGeneral(&radio_transmit, &hspi1, GPIOE, GPIO_PIN_15, GPIOD, GPIO_PIN_11, RHModeRx, RF95_FREQUENCY_924_MHZ, 0, '0');
    // cad_timout_zero bc radios now on different frequencies, tx_header_to is a placeholder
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
        .lora_buff = {0} // Initialize the LoRa buffer to zero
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
    memset(radio_transmit.LoRa_buff, 0, RH_RF95_FIFO_SIZE); // Clear the buffer before transmitting
    memcpy(radio_transmit.LoRa_buff, packaged_data, sizeof(*packaged_data)); // Copy the packaged data into the buffer
    
    RF95_send(&radio_transmit, radio_transmit.LoRa_buff, RH_RF95_FIFO_SIZE); // Send the data over the radio
}
RadioRxStatus RadioReceive(uint8_t *buffer, size_t capacity, size_t *received_length){
    if(RF95_Check_PayloadCRCError(&radio_receive)) {
        size_t length = RF95_read(&radio_receive, RH_RF95_REG_13_RX_NB_BYTES);
        *received_length = length;
        if(length == 0) {
            return RADIO_RX_EMPTY;  
        }
        if (length > capacity) {
            return RADIO_RX_TOO_LARGE;
        }
        RF95_receive(&radio_receive, buffer); //TODO: Implement timeout and error handling
        return RADIO_RX_OK;
    }
    return RADIO_RX_CRC_ERROR;
}