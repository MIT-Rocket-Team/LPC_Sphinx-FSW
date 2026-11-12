#include "mmc5983ma_drv.h"
#include "mmc5983ma.h"
#include "mmc5983ma_stm32.h"
#include "sphinx_io.h"
#include <stdint.h>

#ifdef MMC5983MA_USE_SPI
extern SPI_HandleTypeDef hspi1;
#else
extern I2C_HandleTypeDef hi2c1;
#endif

#if defined(MMC5983MA_USE_SPI) && (!defined(MMC5983MA_CS_PORT) || !defined(MMC5983MA_CS_PIN))
#define MMC5983MA_CS_UNCONFIGURED
#endif

mmc5983ma_dev mmc5983ma_io;

int8_t mag_config() {
#ifdef MMC5983MA_CS_UNCONFIGURED
    // TODO: read the chip select off the schematic and define MMC5983MA_CS_PORT
    // and MMC5983MA_CS_PIN in the Makefile, e.g. -DMMC5983MA_CS_PORT=GPIOB
    // -DMMC5983MA_CS_PIN=GPIO_PIN_2. until then this returns without touching any
    // GPIO, rather than driving an unidentified output that may be an actuator
    // enable. candidates are PE1/PE4/PE6/PE13, PB0/PB1/PB2 and PD3/PD4.
    return MMC5983MA_E_INVALID_CONFIG;
#else
#ifdef MMC5983MA_USE_SPI
    mmc5983ma_assignSPI(&hspi1, MMC5983MA_CS_PORT, MMC5983MA_CS_PIN);
    mmc5983ma_io.read = mmc5983ma_spi_read;
    mmc5983ma_io.write = mmc5983ma_spi_write;
#else
    mmc5983ma_assignI2C(&hi2c1);
    mmc5983ma_io.read = mmc5983ma_i2c_read;
    mmc5983ma_io.write = mmc5983ma_i2c_write;
#endif
    mmc5983ma_io.delay_ms = mmc5983ma_delay_ms;
    mmc5983ma_io.intf_ptr = NULL;

    return mmc5983ma_init(&mmc5983ma_io, &mmc5983ma_default_config);
#endif
}

int8_t mag_read_field(MagnReadings* readings) {
    mmc5983ma_data data = {0};

    int8_t status = mmc5983ma_read_data(&mmc5983ma_io, &data);

    if (status != MMC5983MA_OK) {
        readings->available = false;
        return status;
    }

    readings->magn_mg[0] = data.gauss[0] * 1000;
    readings->magn_mg[1] = data.gauss[1] * 1000;
    readings->magn_mg[2] = data.gauss[2] * 1000;
    readings->available = true;

    return 0;
}
