#ifndef ICM40609_STM32_H
#define ICM40609_STM32_H

/* STM32H7 platform layer: SPI + software CS, DWT delay/timestamp, DMA burst
 * read, and the MPU region that makes the DMA buffers non-cacheable. */

#include <stdbool.h>
#include "stm32h7xx_hal.h"
#include "icm40609_drv.h"

typedef void (*icm40609_dma_done_cb_t)(const uint8_t *rx_data, size_t len, void *user);

typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef      *cs_port;
    uint16_t           cs_pin;
    uint32_t           timeout_ms;
    volatile uint8_t   dma_busy;
    size_t                 dma_len;
    icm40609_dma_done_cb_t dma_cb;
    void                  *dma_user;
} icm40609_stm32_t;

/* Call once early in main(), before caches/DMA are used. If CubeMX already
 * generates an MPU config, merge this region into it instead. */
void icm40609_stm32_config_dma_mpu(void);

/* Blocking (polled) bus; fills `bus` for icm40609_init(). */
void icm40609_stm32_init(icm40609_stm32_t *p, SPI_HandleTypeDef *hspi,
                         GPIO_TypeDef *cs_port, uint16_t cs_pin, icm40609_bus_t *bus);

/* Free-running CPU cycle counter for timestamps. */
uint32_t icm40609_stm32_cycles(void);

/* Non-blocking burst read. `data` in the callback points at the first data
 * byte (address byte skipped). Returns 0 if started, -1 if busy/failed. */
int  icm40609_stm32_read_dma(icm40609_stm32_t *p, uint8_t reg, size_t len,
                             icm40609_dma_done_cb_t cb, void *user);

/* Call from HAL_SPI_TxRxCpltCallback (ok=true) and HAL_SPI_ErrorCallback (ok=false). */
void icm40609_stm32_on_spi_done(icm40609_stm32_t *p, SPI_HandleTypeDef *hspi, bool ok);

#endif
