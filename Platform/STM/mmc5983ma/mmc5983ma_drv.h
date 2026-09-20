#ifndef __MMC5983MA_DRV_H__
#define __MMC5983MA_DRV_H__

#include <stdbool.h>
#include <stdint.h>
#include "sphinx_io.h"

int8_t mag_config();

int8_t mag_read_field(MagnetometerReadings* readings);

#endif
