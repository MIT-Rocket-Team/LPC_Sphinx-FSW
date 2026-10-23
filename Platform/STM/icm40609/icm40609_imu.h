#ifndef ICM40609_IMU_H
#define ICM40609_IMU_H

/* Application-level API (the analog of vl53l1x_tof): owns the driver
 * instance, the polled path, and the INT1 data-ready + DMA path. */

#include <stdbool.h>
#include "icm40609_drv.h"
#include "icm40609_stm32.h"

/* cfg may be NULL for defaults (+-16 g, 2000 dps, 1 kHz, INT1 DRDY on). */
icm40609_status_t icm40609_imu_init(SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port,
                                    uint16_t cs_pin, const icm40609_config_t *cfg);

/* Bring-up path: blocking read. Returns ICM40609_ERR_BUSY if a DMA read is in flight. */
icm40609_status_t icm40609_imu_poll(icm40609_sample_t *out);

/* Production path: call from HAL_GPIO_EXTI_Callback for the IMU INT1 pin. */
void icm40609_imu_on_int1_exti(void);

/* Fetch the newest DMA-read sample once; returns false if none is new.
 * ts_cycles (optional) is the DWT cycle count captured at the INT1 edge. */
bool icm40609_imu_get_latest(icm40609_sample_t *out, uint32_t *ts_cycles);

/* Number of INT1 events dropped because a previous DMA read was still running. */
uint32_t icm40609_imu_dropped(void);

#endif
