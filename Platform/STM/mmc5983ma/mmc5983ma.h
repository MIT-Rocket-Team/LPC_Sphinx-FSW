#ifndef __MMC5983MA_H__
#define __MMC5983MA_H__

#include "mmc5983ma_defs.h"

extern const mmc5983ma_config mmc5983ma_default_config;

int8_t mmc5983ma_init(mmc5983ma_dev *dev, const mmc5983ma_config *cfg);

int8_t mmc5983ma_read_data(mmc5983ma_dev *dev, mmc5983ma_data *data);

int8_t mmc5983ma_data_ready(mmc5983ma_dev *dev, bool *ready);

int8_t mmc5983ma_read_temperature(mmc5983ma_dev *dev, double *temp_c);

int8_t mmc5983ma_do_set(mmc5983ma_dev *dev);
int8_t mmc5983ma_do_reset(mmc5983ma_dev *dev);

int8_t mmc5983ma_measure_offset(mmc5983ma_dev *dev);

int8_t mmc5983ma_soft_reset(mmc5983ma_dev *dev);

#endif
