#ifndef __RFM95W_DRV_H__
#define __RFM95W_DRV_H__

#include <stdbool.h>
#include <stdint.h>
#include <sphinx_io.h>
#include <rfm95w.h>

int8_t rfm95w_calibrate();


int8_t RadioConfig(/* RX/TX MODE, PINS, FREQUENCY */);
int8_t RadioGetHealth(FC_Health* health);

void RadioTransmit(uint8_t* data, uint16_t len);

void RadioReceive(uint8_t* data, uint16_t len);

#endif