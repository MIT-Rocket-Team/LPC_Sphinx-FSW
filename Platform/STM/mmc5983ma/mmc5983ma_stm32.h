#ifndef __MMC5983MA_STM32_H__
#define __MMC5983MA_STM32_H__

#include "mmc5983ma_defs.h"
#include "stm32h7xx_hal.h"

#ifdef FREERTOS_ENABLED
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#endif

#define MMC5983MA_I2C_ADDR       UINT8_C(0x30)
#define MMC5983MA_I2C_TIMEOUT_MS UINT32_C(100)
#define MMC5983MA_SPI_TIMEOUT_MS UINT32_C(100)

#define MMC5983MA_SPI_READ_BIT   UINT8_C(0x80)
#define MMC5983MA_SPI_ADDR_MASK  UINT8_C(0x3F)

#define MMC5983MA_MAX_XFER_LEN   UINT8_C(8)

void mmc5983ma_assignI2C(I2C_HandleTypeDef *hi2c_device);
void mmc5983ma_assignSPI(SPI_HandleTypeDef *hspi_device, GPIO_TypeDef *cs_port, uint16_t cs_pin);

int8_t mmc5983ma_i2c_read(uint8_t reg_addr, uint8_t *read_data, uint32_t len, void *intf_ptr);
int8_t mmc5983ma_i2c_write(uint8_t reg_addr, const uint8_t *write_data, uint32_t len, void *intf_ptr);

int8_t mmc5983ma_spi_read(uint8_t reg_addr, uint8_t *read_data, uint32_t len, void *intf_ptr);
int8_t mmc5983ma_spi_write(uint8_t reg_addr, const uint8_t *write_data, uint32_t len, void *intf_ptr);

void mmc5983ma_delay_ms(uint32_t period_ms, void *intf_ptr);

#endif
