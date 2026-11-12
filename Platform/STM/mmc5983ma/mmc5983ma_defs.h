#ifndef __MMC5983MA_DEFS_H__
#define __MMC5983MA_DEFS_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MMC5983MA_OK                 INT8_C(0)
#define MMC5983MA_E_NULL_PTR         INT8_C(-1)
#define MMC5983MA_E_COM_FAIL         INT8_C(-2)
#define MMC5983MA_E_DEV_NOT_FOUND    INT8_C(-3)
#define MMC5983MA_E_TIMEOUT          INT8_C(-4)
#define MMC5983MA_E_INVALID_CONFIG   INT8_C(-5)
#define MMC5983MA_E_OTP_FAIL         INT8_C(-6)

#define MMC5983MA_REG_XOUT0          UINT8_C(0x00)
#define MMC5983MA_REG_XOUT1          UINT8_C(0x01)
#define MMC5983MA_REG_YOUT0          UINT8_C(0x02)
#define MMC5983MA_REG_YOUT1          UINT8_C(0x03)
#define MMC5983MA_REG_ZOUT0          UINT8_C(0x04)
#define MMC5983MA_REG_ZOUT1          UINT8_C(0x05)
#define MMC5983MA_REG_XYZOUT2        UINT8_C(0x06)
#define MMC5983MA_REG_TOUT           UINT8_C(0x07)
#define MMC5983MA_REG_STATUS         UINT8_C(0x08)
#define MMC5983MA_REG_CONTROL0       UINT8_C(0x09)
#define MMC5983MA_REG_CONTROL1       UINT8_C(0x0A)
#define MMC5983MA_REG_CONTROL2       UINT8_C(0x0B)
#define MMC5983MA_REG_CONTROL3       UINT8_C(0x0C)
#define MMC5983MA_REG_PRODUCT_ID     UINT8_C(0x2F)

#define MMC5983MA_PRODUCT_ID_VALUE   UINT8_C(0x30)

#define MMC5983MA_XYZ_FRAME_LEN      UINT8_C(7)

#define MMC5983MA_STATUS_MEAS_M_DONE UINT8_C(0x01)
#define MMC5983MA_STATUS_MEAS_T_DONE UINT8_C(0x02)
#define MMC5983MA_STATUS_OTP_RD_DONE UINT8_C(0x10)

#define MMC5983MA_CTRL0_TM_M         UINT8_C(0x01)
#define MMC5983MA_CTRL0_TM_T         UINT8_C(0x02)
#define MMC5983MA_CTRL0_INT_MEAS_EN  UINT8_C(0x04)
#define MMC5983MA_CTRL0_SET          UINT8_C(0x08)
#define MMC5983MA_CTRL0_RESET        UINT8_C(0x10)
#define MMC5983MA_CTRL0_AUTO_SR_EN   UINT8_C(0x20)
#define MMC5983MA_CTRL0_OTP_READ     UINT8_C(0x40)

#define MMC5983MA_CTRL0_PERSISTENT   (MMC5983MA_CTRL0_INT_MEAS_EN | MMC5983MA_CTRL0_AUTO_SR_EN)

#define MMC5983MA_CTRL1_BW_MASK      UINT8_C(0x03)
#define MMC5983MA_CTRL1_X_INHIBIT    UINT8_C(0x04)
#define MMC5983MA_CTRL1_YZ_INHIBIT   UINT8_C(0x18)
#define MMC5983MA_CTRL1_SW_RST       UINT8_C(0x80)

#define MMC5983MA_CTRL2_CM_FREQ_MASK UINT8_C(0x07)
#define MMC5983MA_CTRL2_CMM_EN       UINT8_C(0x08)
#define MMC5983MA_CTRL2_PRD_SET_MASK UINT8_C(0x70)
#define MMC5983MA_CTRL2_PRD_SET_POS  UINT8_C(4)
#define MMC5983MA_CTRL2_EN_PRD_SET   UINT8_C(0x80)

#define MMC5983MA_CTRL3_SPI_3W       UINT8_C(0x40)

#define MMC5983MA_COUNTS_PER_GAUSS   (16384.0)
#define MMC5983MA_NULL_FIELD_COUNTS  (131072.0)

#define MMC5983MA_TEMP_C_PER_COUNT   (0.8)
#define MMC5983MA_TEMP_C_OFFSET      (-75.0)

#define MMC5983MA_POWER_ON_TIME_MS   UINT32_C(10)
#define MMC5983MA_SET_RESET_TIME_MS  UINT32_C(1)
#define MMC5983MA_MEAS_TIMEOUT_MS    UINT32_C(20)
#define MMC5983MA_OTP_TIMEOUT_MS     UINT32_C(20)

typedef enum {
    MMC5983MA_BW_100HZ = 0x00,
    MMC5983MA_BW_200HZ = 0x01,
    MMC5983MA_BW_400HZ = 0x02,
    MMC5983MA_BW_800HZ = 0x03
} mmc5983ma_bandwidth;

typedef enum {
    MMC5983MA_ODR_ONESHOT = 0x00,
    MMC5983MA_ODR_1HZ     = 0x01,
    MMC5983MA_ODR_10HZ    = 0x02,
    MMC5983MA_ODR_20HZ    = 0x03,
    MMC5983MA_ODR_50HZ    = 0x04,
    MMC5983MA_ODR_100HZ   = 0x05,
    MMC5983MA_ODR_200HZ   = 0x06,
    MMC5983MA_ODR_1000HZ  = 0x07
} mmc5983ma_odr;

typedef enum {
    MMC5983MA_PRD_SET_1    = 0x00,
    MMC5983MA_PRD_SET_25   = 0x01,
    MMC5983MA_PRD_SET_75   = 0x02,
    MMC5983MA_PRD_SET_100  = 0x03,
    MMC5983MA_PRD_SET_250  = 0x04,
    MMC5983MA_PRD_SET_500  = 0x05,
    MMC5983MA_PRD_SET_1000 = 0x06,
    MMC5983MA_PRD_SET_2000 = 0x07
} mmc5983ma_prd_set;

typedef struct {
    mmc5983ma_bandwidth bandwidth;
    mmc5983ma_odr odr;
    mmc5983ma_prd_set prd_set;

    bool auto_set_reset;
    bool periodic_set;
    bool measure_offset;
} mmc5983ma_config;

typedef int8_t (*mmc5983ma_read_fptr_t)(uint8_t reg_addr, uint8_t *read_data, uint32_t len, void *intf_ptr);
typedef int8_t (*mmc5983ma_write_fptr_t)(uint8_t reg_addr, const uint8_t *write_data, uint32_t len, void *intf_ptr);
typedef void (*mmc5983ma_delay_fptr_t)(uint32_t period_ms, void *intf_ptr);

typedef struct {
    mmc5983ma_read_fptr_t read;
    mmc5983ma_write_fptr_t write;
    mmc5983ma_delay_fptr_t delay_ms;
    void *intf_ptr;

    mmc5983ma_config config;

    uint8_t ctrl0_shadow;
    uint8_t ctrl1_shadow;
    uint8_t ctrl2_shadow;

    double zero_counts[3];
    bool offset_valid;
} mmc5983ma_dev;

typedef struct {
    uint32_t raw[3];
    double gauss[3];
} mmc5983ma_data;

#endif
