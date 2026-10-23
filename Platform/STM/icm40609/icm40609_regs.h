#ifndef ICM40609_REGS_H
#define ICM40609_REGS_H

/*
 * !!! VERIFY EVERYTHING IN THIS FILE against the ICM-40609-D datasheet. !!!
 * Addresses/bit fields below come from ICM-426xx-family conventions, not from
 * the -40609-D register map.
 */

/* ---- Bank 0 registers (VERIFY) ---- */
#define ICM40609_REG_DEVICE_CONFIG   0x11u
#define ICM40609_REG_INT_CONFIG      0x14u
#define ICM40609_REG_TEMP_DATA1      0x1Du  /* temp(2) accel(6) gyro(6) are contiguous */
#define ICM40609_REG_ACCEL_DATA_X1   0x1Fu
#define ICM40609_REG_GYRO_DATA_X1    0x25u
#define ICM40609_REG_INT_STATUS      0x2Du
#define ICM40609_REG_PWR_MGMT0       0x4Eu
#define ICM40609_REG_GYRO_CONFIG0    0x4Fu
#define ICM40609_REG_ACCEL_CONFIG0   0x50u
#define ICM40609_REG_INT_CONFIG0     0x63u
#define ICM40609_REG_INT_CONFIG1     0x64u
#define ICM40609_REG_INT_SOURCE0     0x65u
#define ICM40609_REG_WHO_AM_I        0x75u
#define ICM40609_REG_BANK_SEL        0x76u

#define ICM40609_WHO_AM_I_VALUE      0x3Bu

/* ---- Bit fields (VERIFY) ---- */
#define ICM40609_DEVCFG_SOFT_RESET   (1u << 0)
#define ICM40609_INTCFG_POL_HIGH     (1u << 0)
#define ICM40609_INTCFG_PUSHPULL     (1u << 1)
#define ICM40609_INTCFG_LATCHED      (1u << 2)
#define ICM40609_INT_STATUS_DRDY     (1u << 3)
#define ICM40609_INTSRC0_DRDY_INT1   (1u << 3)
#define ICM40609_PWR_ACCEL_LN        (3u << 0)
#define ICM40609_PWR_GYRO_LN         (3u << 2)

/* ---- SPI framing ---- */
#define ICM40609_SPI_READ_FLAG       0x80u

/* ---- Timing, ms/us (VERIFY all against datasheet) ---- */
#define ICM40609_T_POWERUP_MS        2u
#define ICM40609_T_SOFT_RESET_MS     2u
#define ICM40609_T_PWR_WRITE_GAP_US  250u
#define ICM40609_T_GYRO_START_MS     30u
#define ICM40609_T_ACCEL_START_MS    10u

#endif
