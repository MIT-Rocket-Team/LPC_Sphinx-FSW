#ifndef ICM40609_DRV_H
#define ICM40609_DRV_H

/* Portable core: register layer, device config, raw reads, scaling.
 * No HAL includes here; all hardware access goes through icm40609_bus_t. */

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "icm40609_error_codes.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Full-duplex transfer of `len` bytes with CS asserted for the whole
     * transfer. Return 0 on success. */
    int  (*spi_txrx)(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len);
    void (*delay_us)(void *ctx, uint32_t us);
    void (*delay_ms)(void *ctx, uint32_t ms);
    void *ctx;
} icm40609_bus_t;

typedef enum { ICM40609_ACCEL_FS_32G = 0, ICM40609_ACCEL_FS_16G = 1,
               ICM40609_ACCEL_FS_8G  = 2, ICM40609_ACCEL_FS_4G  = 3 } icm40609_accel_fs_t;

typedef enum { ICM40609_GYRO_FS_2000DPS = 0, ICM40609_GYRO_FS_1000DPS = 1,
               ICM40609_GYRO_FS_500DPS  = 2, ICM40609_GYRO_FS_250DPS  = 3,
                ICM40609_GYRO_FS_125DPS  = 4, ICM40609_GYRO_FS_62_5DPS = 5, 
                ICM40609_GYRO_FS_31_25DPS = 6, ICM40609_GYRO_FS_15_625DPS = 7 } icm40609_gyro_fs_t;

typedef enum { ICM40609_ODR_32KHZ = 1, ICM40609_ODR_16KHZ = 2, ICM40609_ODR_8KHZ = 3, 
                ICM40609_ODR_4KHZ = 4, ICM40609_ODR_2KHZ = 5,
               ICM40609_ODR_1KHZ = 6, ICM40609_ODR_200HZ = 7, ICM40609_ODR_100HZ = 8 } icm40609_odr_t;

typedef struct {
    icm40609_accel_fs_t accel_fs;
    icm40609_gyro_fs_t  gyro_fs;
    icm40609_odr_t      accel_odr;
    icm40609_odr_t      gyro_odr;
    bool                enable_int1_drdy;
} icm40609_config_t;

typedef struct { int16_t accel[3]; int16_t gyro[3]; int16_t temp; } icm40609_raw_t;
typedef struct { float accel_g[3]; float gyro_dps[3]; float temp_c; } icm40609_sample_t;

typedef struct {
    icm40609_bus_t    bus;
    icm40609_config_t cfg;
    float             accel_lsb_per_g;
    float             gyro_lsb_per_dps;
} icm40609_t;

/* Register layer */
icm40609_status_t icm40609_read_regs (icm40609_t *d, uint8_t reg, uint8_t *buf, size_t len);
icm40609_status_t icm40609_write_reg (icm40609_t *d, uint8_t reg, uint8_t val);
icm40609_status_t icm40609_write_reg_verified(icm40609_t *d, uint8_t reg, uint8_t val);

/* Device layer */
icm40609_status_t icm40609_init(icm40609_t *d, const icm40609_bus_t *bus, const icm40609_config_t *cfg);
icm40609_status_t icm40609_who_am_i(icm40609_t *d, uint8_t *id);
icm40609_status_t icm40609_data_ready(icm40609_t *d, bool *ready);

/* Data layer */
icm40609_status_t icm40609_read_raw(icm40609_t *d, icm40609_raw_t *out);
void              icm40609_parse_burst(const uint8_t b[14], icm40609_raw_t *out);
void              icm40609_scale(const icm40609_t *d, const icm40609_raw_t *raw, icm40609_sample_t *out);

#ifdef __cplusplus
}
#endif
#endif
