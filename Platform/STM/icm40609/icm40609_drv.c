#include "icm40609_drv.h"
#include "icm40609_regs.h"
#include <string.h>

#define MAX_BURST 32u

static float accel_fs_g(icm40609_accel_fs_t fs)
{
    switch (fs) {
    case ICM40609_ACCEL_FS_32G: return 32.0f;
    case ICM40609_ACCEL_FS_16G: return 16.0f;
    case ICM40609_ACCEL_FS_8G:  return 8.0f;
    default:                    return 4.0f;
    }
}

static float gyro_fs_dps(icm40609_gyro_fs_t fs)
{
    switch (fs) {
    case ICM40609_GYRO_FS_2000DPS: return 2000.0f;
    case ICM40609_GYRO_FS_1000DPS: return 1000.0f;
    case ICM40609_GYRO_FS_500DPS:  return 500.0f;
    case ICM40609_GYRO_FS_250DPS:  return 250.0f;
    case ICM40609_GYRO_FS_125DPS:  return 125.0f;
    case ICM40609_GYRO_FS_62_5DPS: return 62.5f;
    case ICM40609_GYRO_FS_31_25DPS: return 31.25f;
    case ICM40609_GYRO_FS_15_625DPS: return 15.625f;
    default:                       return 2000.0f;
    }
}

/* ---------------- register layer ---------------- */

icm40609_status_t icm40609_read_regs(icm40609_t *d, uint8_t reg, uint8_t *buf, size_t len)
{
    uint8_t tx[1 + MAX_BURST] = {0}, rx[1 + MAX_BURST];
    if (!d || !buf || len == 0 || len > MAX_BURST) return ICM40609_ERR_ARG;
    tx[0] = reg | ICM40609_SPI_READ_FLAG;
    if (d->bus.spi_txrx(d->bus.ctx, tx, rx, len + 1) != 0) return ICM40609_ERR_BUS;
    memcpy(buf, &rx[1], len);
    return ICM40609_OK;
}

icm40609_status_t icm40609_write_reg(icm40609_t *d, uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & ~ICM40609_SPI_READ_FLAG), val }, rx[2];
    if (!d) return ICM40609_ERR_ARG;
    return d->bus.spi_txrx(d->bus.ctx, tx, rx, 2) == 0 ? ICM40609_OK : ICM40609_ERR_BUS;
}

icm40609_status_t icm40609_write_reg_verified(icm40609_t *d, uint8_t reg, uint8_t val)
{
    uint8_t rb;
    icm40609_status_t s = icm40609_write_reg(d, reg, val);
    if (s != ICM40609_OK) return s;
    s = icm40609_read_regs(d, reg, &rb, 1);
    if (s != ICM40609_OK) return s;
    return rb == val ? ICM40609_OK : ICM40609_ERR_VERIFY;
}

/* ---------------- device layer ---------------- */

icm40609_status_t icm40609_who_am_i(icm40609_t *d, uint8_t *id)
{
    return icm40609_read_regs(d, ICM40609_REG_WHO_AM_I, id, 1);
}

icm40609_status_t icm40609_data_ready(icm40609_t *d, bool *ready)
{
    uint8_t st;
    icm40609_status_t s = icm40609_read_regs(d, ICM40609_REG_INT_STATUS, &st, 1);
    if (s == ICM40609_OK) *ready = (st & ICM40609_INT_STATUS_DRDY) != 0;
    return s;
}

icm40609_status_t icm40609_init(icm40609_t *d, const icm40609_bus_t *bus, const icm40609_config_t *cfg)
{
    icm40609_status_t s;
    uint8_t id;

    if (!d || !bus || !cfg || !bus->spi_txrx || !bus->delay_ms || !bus->delay_us) return ICM40609_ERR_ARG;
    d->bus = *bus;
    d->cfg = *cfg;
    d->accel_lsb_per_g   = 32768.0f / accel_fs_g(cfg->accel_fs);
    d->gyro_lsb_per_dps  = 32768.0f / gyro_fs_dps(cfg->gyro_fs);

    d->bus.delay_ms(d->bus.ctx, ICM40609_T_POWERUP_MS);

    /* Soft reset; part may not ACK cleanly mid-reset, so ignore bus status. */
    (void)icm40609_write_reg(d, ICM40609_REG_DEVICE_CONFIG, ICM40609_DEVCFG_SOFT_RESET);
    d->bus.delay_ms(d->bus.ctx, ICM40609_T_SOFT_RESET_MS);

    if ((s = icm40609_who_am_i(d, &id)) != ICM40609_OK) return s;
    if (id != ICM40609_WHO_AM_I_VALUE) return ICM40609_ERR_ID;

    /* TODO: force SPI-only interface if the part has a bit for it (VERIFY). */

    /* Full-scale + ODR. Field layout (FS in [7:5], ODR in [3:0]) is VERIFY. */
    if ((s = icm40609_write_reg_verified(d, ICM40609_REG_ACCEL_CONFIG0,
            (uint8_t)((cfg->accel_fs << 5) | cfg->accel_odr))) != ICM40609_OK) return s;
    if ((s = icm40609_write_reg_verified(d, ICM40609_REG_GYRO_CONFIG0,
            (uint8_t)((cfg->gyro_fs << 5) | cfg->gyro_odr))) != ICM40609_OK) return s;

    if (cfg->enable_int1_drdy) {
        if ((s = icm40609_write_reg_verified(d, ICM40609_REG_INT_CONFIG,
                ICM40609_INTCFG_POL_HIGH | ICM40609_INTCFG_PUSHPULL)) != ICM40609_OK) return s;
        /* VERIFY: on the 426xx family INT_CONFIG1 resets with an async-reset bit
         * that must be cleared for proper INT pulses. */
        if ((s = icm40609_write_reg(d, ICM40609_REG_INT_CONFIG1, 0x00)) != ICM40609_OK) return s;
        if ((s = icm40609_write_reg_verified(d, ICM40609_REG_INT_SOURCE0,
                ICM40609_INTSRC0_DRDY_INT1)) != ICM40609_OK) return s;
    }

    /* Power on last; respect required gaps after PWR_MGMT0 writes. */
    if ((s = icm40609_write_reg(d, ICM40609_REG_PWR_MGMT0,
            ICM40609_PWR_ACCEL_LN | ICM40609_PWR_GYRO_LN)) != ICM40609_OK) return s;
    d->bus.delay_us(d->bus.ctx, ICM40609_T_PWR_WRITE_GAP_US);
    d->bus.delay_ms(d->bus.ctx, ICM40609_T_GYRO_START_MS);
    return ICM40609_OK;
}

/* ---------------- data layer ---------------- */

static inline int16_t be16(const uint8_t *p) { return (int16_t)(((uint16_t)p[0] << 8) | p[1]); }

void icm40609_parse_burst(const uint8_t b[14], icm40609_raw_t *out)
{
    out->temp = be16(&b[0]);
    for (int i = 0; i < 3; i++) out->accel[i] = be16(&b[2 + 2*i]);
    for (int i = 0; i < 3; i++) out->gyro[i]  = be16(&b[8 + 2*i]);
}

icm40609_status_t icm40609_read_raw(icm40609_t *d, icm40609_raw_t *out)
{
    uint8_t b[14];
    icm40609_status_t s = icm40609_read_regs(d, ICM40609_REG_TEMP_DATA1, b, sizeof b);
    if (s == ICM40609_OK) icm40609_parse_burst(b, out);
    return s;
}

void icm40609_scale(const icm40609_t *d, const icm40609_raw_t *raw, icm40609_sample_t *out)
{
    for (int i = 0; i < 3; i++) {
        out->accel_g[i]  = (float)raw->accel[i] / d->accel_lsb_per_g;
        out->gyro_dps[i] = (float)raw->gyro[i]  / d->gyro_lsb_per_dps;
    }
    out->temp_c = (float)raw->temp / 132.48f + 25.0f;  /* VERIFY sensitivity/offset */
}
