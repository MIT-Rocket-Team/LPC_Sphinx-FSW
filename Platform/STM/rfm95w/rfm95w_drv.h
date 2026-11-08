#ifndef __RFM95W_DRV_H__
#define __RFM95W_DRV_H__

#include <stdbool.h>
#include <stdint.h>
#include <sphinx_io.h>
#include <rfm95w.h>

int8_t RadioConfig();
int8_t RadioConfigGeneral(RF95_Radio *radio, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin, GPIO_TypeDef *reset_port, 
    uint16_t reset_pin, RHMode mode, RF95_Frequency frequency, uint16_t cad_timeout, char tx_header_to);
void RadioGetTemp(FC_Health* health);

void RadioTransmit(sensor_data_telemetry* packaged_data);

RadioRxStatus RadioReceive(uint8_t *buffer, size_t capacity, size_t *received_length);

#endif