#ifndef __RFM95W_DRV_H__
#define __RFM95W_DRV_H__

#include <stdbool.h>
#include <stdint.h>
#include "sphinx_io.h"

// entrypoint into rfm95w driver, with abstractions for initialization and reading

int8_t rfm95w_config(); 

// TODO: Turn on shared mode between FSK and LoRa be setting 0x01 OPMODE's 6th bit to 1
int8_t rfm95w_read_altitude(0x3C); 
// 

#endif