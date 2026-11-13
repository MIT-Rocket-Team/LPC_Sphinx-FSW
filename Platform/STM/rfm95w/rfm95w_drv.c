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
    int8_t receive_status = RadioConfigGeneral(&radio_receive, &hspi1, GPIOE, GPIO_PIN_14, GPIOD, GPIO_PIN_10, RF95_FREQUENCY_868_MHZ, 0, '0');
    int8_t transmit_status = RadioConfigGeneral(&radio_transmit, &hspi1, GPIOE, GPIO_PIN_15, GPIOD, GPIO_PIN_11, RF95_FREQUENCY_924_MHZ, 0, '0');
    if (!receive_status || !transmit_status) {
        return 0;
    }
    RF95_setModeRx_Continuous(&radio_receive);
    // cad_timout_zero bc radios now on different frequencies, tx_header_to is a placeholder
    return 1;
}

int8_t RadioConfigGeneral(RF95_Radio *radio, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin, GPIO_TypeDef *reset_port, 
    uint16_t reset_pin, RF95_Frequency frequency, uint16_t cad_timeout, char tx_header_to) { 
    *radio = (RF95_Radio){
        .spi = spi,
        .cs_port = cs_port,
        .cs_pin = cs_pin,
        .reset_port = reset_port,
        .reset_pin = reset_pin,
        .mode = RHModeInitializing,
        .frequency = frequency,
        .cad_timeout = cad_timeout,
        .tx_header_to = tx_header_to,
        .LoRa_buff = {0}
    };
    int8_t status; 
    RF95_Delay(100);
    RF95_RadioConfigure(radio); // function in lower rfm95w.c code
    status = RF95_Init(radio); 
    return status; // 0 bad, 1 good
}


void RadioGetTemp(FC_Health* health){
    /* health->power_board_core_temp = rfm95w_read_temp(); */ // older implementation getting ambient temperature from radio chip
} 

//TODO: Write Implementation for transmit and receive functions:

// Starts sending the telemetry packet and returns immediately.
// If the previous packet is still on air, this one is skipped.
// 0 = started, -1 = skipped (radio busy) or send failed.
// RF95_send copies straight into the radio's FIFO, so no staging buffer is needed.
int8_t RadioTransmit(sensor_data_telemetry* packaged_data) {
    if (RF95_tx_busy(&radio_transmit)) {
        return -1;
    }

    
    memset(radio_transmit.LoRa_buff, 0, RH_RF95_MAX_MESSAGE_LEN); // Clear the buffer before transmitting
    memcpy(radio_transmit.LoRa_buff, packaged_data, sizeof(*packaged_data)); // Copy the packaged data into the buffer
    
    return RF95_send(&radio_transmit, radio_transmit.LoRa_buff, RH_RF95_MAX_MESSAGE_LEN); // Send the data over the radio
}
RadioRxStatus RadioReceive(sphinx_uplink *uplink_buf){
    if (radio_receive.LoRa_buff == NULL) {
        return RADIO_RX_IO_ERROR;
    }

    if (!RF95_Check_RxDone(&radio_receive)) {
        return RADIO_RX_EMPTY;
    }

    if (RF95_Check_PayloadCRCError(&radio_receive)) {
        RF95_Clear_IRQ(&radio_receive);
        return RADIO_RX_CRC_ERROR;
    }

    size_t length = (uint8_t)RF95_read(&radio_receive, RH_RF95_REG_13_RX_NB_BYTES);
    if (length == 0) {
        RF95_Clear_IRQ(&radio_receive);
        return RADIO_RX_EMPTY;
    }
    if (length > RH_RF95_MAX_MESSAGE_LEN ) {
        RF95_Clear_IRQ(&radio_receive);
        return RADIO_RX_TOO_LARGE;
    }

    if (!RF95_receive(&radio_receive, radio_receive.LoRa_buff)) {
        RF95_Clear_IRQ(&radio_receive);
        RF95_setModeRx_Continuous(&radio_receive);
        return RADIO_RX_IO_ERROR;
    }
    // Assuming data can only be received if its the size of sphinx_uplink (currently one byte). 
    //If its greater than a byte, the rest of the data will be ignored for now
    if(length == sizeof(*uplink_buf)) {
        memcpy(uplink_buf, radio_receive.LoRa_buff, sizeof(*uplink_buf));
    } else {
        RF95_Clear_IRQ(&radio_receive);
        RF95_setModeRx_Continuous(&radio_receive);
        return RADIO_RX_TOO_SMALL;
    }
    RF95_setModeRx_Continuous(&radio_receive);
    return RADIO_RX_OK;
}