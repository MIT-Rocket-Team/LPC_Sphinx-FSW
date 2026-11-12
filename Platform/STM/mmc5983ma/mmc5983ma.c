#include "mmc5983ma.h"

const mmc5983ma_config mmc5983ma_default_config = {
    .bandwidth      = MMC5983MA_BW_100HZ,
    .odr            = MMC5983MA_ODR_100HZ,
    .prd_set        = MMC5983MA_PRD_SET_100,
    .auto_set_reset = true,
    .periodic_set   = true,
    .measure_offset = true
};

static int8_t mmc5983ma_null_check(const mmc5983ma_dev *dev) {
    if (dev == NULL || dev->read == NULL || dev->write == NULL || dev->delay_ms == NULL) {
        return MMC5983MA_E_NULL_PTR;
    }
    return MMC5983MA_OK;
}

static int8_t mmc5983ma_get_reg(mmc5983ma_dev *dev, uint8_t reg, uint8_t *data, uint32_t len) {
    if (dev->read(reg, data, len, dev->intf_ptr) != 0) return MMC5983MA_E_COM_FAIL;
    return MMC5983MA_OK;
}

static int8_t mmc5983ma_set_reg(mmc5983ma_dev *dev, uint8_t reg, uint8_t value) {
    if (dev->write(reg, &value, 1, dev->intf_ptr) != 0) return MMC5983MA_E_COM_FAIL;
    return MMC5983MA_OK;
}

static int8_t mmc5983ma_command(mmc5983ma_dev *dev, uint8_t cmd_bits) {
    return mmc5983ma_set_reg(dev, MMC5983MA_REG_CONTROL0, dev->ctrl0_shadow | cmd_bits);
}

static void mmc5983ma_decode_xyz(const uint8_t *frame, uint32_t *raw) {
    raw[0] = ((uint32_t)frame[0] << 10) | ((uint32_t)frame[1] << 2) | ((frame[6] >> 6) & 0x03u);
    raw[1] = ((uint32_t)frame[2] << 10) | ((uint32_t)frame[3] << 2) | ((frame[6] >> 4) & 0x03u);
    raw[2] = ((uint32_t)frame[4] << 10) | ((uint32_t)frame[5] << 2) | ((frame[6] >> 2) & 0x03u);
}

static int8_t mmc5983ma_wait_meas_done(mmc5983ma_dev *dev) {
    uint8_t status = 0;

    for (uint32_t waited = 0; waited <= MMC5983MA_MEAS_TIMEOUT_MS; waited++) {
        int8_t rslt = mmc5983ma_get_reg(dev, MMC5983MA_REG_STATUS, &status, 1);
        if (rslt != MMC5983MA_OK) return rslt;

        if (status & MMC5983MA_STATUS_MEAS_M_DONE) {
            return mmc5983ma_set_reg(dev, MMC5983MA_REG_STATUS, MMC5983MA_STATUS_MEAS_M_DONE);
        }

        dev->delay_ms(1, dev->intf_ptr);
    }

    return MMC5983MA_E_TIMEOUT;
}

static int8_t mmc5983ma_wait_otp_read(mmc5983ma_dev *dev) {
    uint8_t status = 0;

    for (uint32_t waited = 0; waited <= MMC5983MA_OTP_TIMEOUT_MS; waited++) {
        int8_t rslt = mmc5983ma_get_reg(dev, MMC5983MA_REG_STATUS, &status, 1);
        if (rslt != MMC5983MA_OK) return rslt;

        if (status & MMC5983MA_STATUS_OTP_RD_DONE) return MMC5983MA_OK;

        dev->delay_ms(1, dev->intf_ptr);
    }

    return MMC5983MA_E_OTP_FAIL;
}

static int8_t mmc5983ma_measure_raw(mmc5983ma_dev *dev, uint32_t *raw) {
    uint8_t frame[MMC5983MA_XYZ_FRAME_LEN];

    int8_t rslt = mmc5983ma_command(dev, MMC5983MA_CTRL0_TM_M);
    if (rslt != MMC5983MA_OK) return rslt;

    rslt = mmc5983ma_wait_meas_done(dev);
    if (rslt != MMC5983MA_OK) return rslt;

    rslt = mmc5983ma_get_reg(dev, MMC5983MA_REG_XOUT0, frame, MMC5983MA_XYZ_FRAME_LEN);
    if (rslt != MMC5983MA_OK) return rslt;

    mmc5983ma_decode_xyz(frame, raw);
    return MMC5983MA_OK;
}

int8_t mmc5983ma_do_set(mmc5983ma_dev *dev) {
    int8_t rslt = mmc5983ma_null_check(dev);
    if (rslt != MMC5983MA_OK) return rslt;

    rslt = mmc5983ma_command(dev, MMC5983MA_CTRL0_SET);
    if (rslt != MMC5983MA_OK) return rslt;

    dev->delay_ms(MMC5983MA_SET_RESET_TIME_MS, dev->intf_ptr);
    return MMC5983MA_OK;
}

int8_t mmc5983ma_do_reset(mmc5983ma_dev *dev) {
    int8_t rslt = mmc5983ma_null_check(dev);
    if (rslt != MMC5983MA_OK) return rslt;

    rslt = mmc5983ma_command(dev, MMC5983MA_CTRL0_RESET);
    if (rslt != MMC5983MA_OK) return rslt;

    dev->delay_ms(MMC5983MA_SET_RESET_TIME_MS, dev->intf_ptr);
    return MMC5983MA_OK;
}

int8_t mmc5983ma_measure_offset(mmc5983ma_dev *dev) {
    uint32_t set_raw[3] = {0};
    uint32_t reset_raw[3] = {0};

    int8_t rslt = mmc5983ma_null_check(dev);
    if (rslt != MMC5983MA_OK) return rslt;

    rslt = mmc5983ma_do_set(dev);
    if (rslt != MMC5983MA_OK) return rslt;
    rslt = mmc5983ma_measure_raw(dev, set_raw);
    if (rslt != MMC5983MA_OK) return rslt;

    rslt = mmc5983ma_do_reset(dev);
    if (rslt != MMC5983MA_OK) return rslt;
    rslt = mmc5983ma_measure_raw(dev, reset_raw);
    if (rslt != MMC5983MA_OK) return rslt;

    for (uint8_t i = 0; i < 3; i++) {
        dev->zero_counts[i] = ((double)set_raw[i] + (double)reset_raw[i]) / 2.0;
    }
    dev->offset_valid = true;

    return mmc5983ma_do_set(dev);
}

int8_t mmc5983ma_soft_reset(mmc5983ma_dev *dev) {
    int8_t rslt = mmc5983ma_null_check(dev);
    if (rslt != MMC5983MA_OK) return rslt;

    rslt = mmc5983ma_set_reg(dev, MMC5983MA_REG_CONTROL1, MMC5983MA_CTRL1_SW_RST);
    if (rslt != MMC5983MA_OK) return rslt;

    dev->delay_ms(MMC5983MA_POWER_ON_TIME_MS, dev->intf_ptr);

    dev->ctrl0_shadow = 0;
    dev->ctrl1_shadow = 0;
    dev->ctrl2_shadow = 0;

    return mmc5983ma_wait_otp_read(dev);
}

int8_t mmc5983ma_init(mmc5983ma_dev *dev, const mmc5983ma_config *cfg) {
    uint8_t product_id = 0;

    int8_t rslt = mmc5983ma_null_check(dev);
    if (rslt != MMC5983MA_OK) return rslt;
    if (cfg == NULL) return MMC5983MA_E_NULL_PTR;

    if ((cfg->odr == MMC5983MA_ODR_200HZ && cfg->bandwidth != MMC5983MA_BW_200HZ) ||
        (cfg->odr == MMC5983MA_ODR_1000HZ && cfg->bandwidth != MMC5983MA_BW_800HZ)) {
        return MMC5983MA_E_INVALID_CONFIG;
    }

    dev->config = *cfg;
    dev->offset_valid = false;
    for (uint8_t i = 0; i < 3; i++) {
        dev->zero_counts[i] = MMC5983MA_NULL_FIELD_COUNTS;
    }

    rslt = mmc5983ma_soft_reset(dev);
    if (rslt != MMC5983MA_OK) return rslt;

    rslt = mmc5983ma_get_reg(dev, MMC5983MA_REG_PRODUCT_ID, &product_id, 1);
    if (rslt != MMC5983MA_OK) return rslt;
    if (product_id != MMC5983MA_PRODUCT_ID_VALUE) return MMC5983MA_E_DEV_NOT_FOUND;

    dev->ctrl1_shadow = (uint8_t)(cfg->bandwidth & MMC5983MA_CTRL1_BW_MASK);
    rslt = mmc5983ma_set_reg(dev, MMC5983MA_REG_CONTROL1, dev->ctrl1_shadow);
    if (rslt != MMC5983MA_OK) return rslt;

    dev->ctrl0_shadow = cfg->auto_set_reset ? MMC5983MA_CTRL0_AUTO_SR_EN : 0;
    rslt = mmc5983ma_set_reg(dev, MMC5983MA_REG_CONTROL0, dev->ctrl0_shadow);
    if (rslt != MMC5983MA_OK) return rslt;

    if (cfg->measure_offset) {
        rslt = mmc5983ma_measure_offset(dev);
        if (rslt != MMC5983MA_OK) return rslt;
    } else {
        rslt = mmc5983ma_do_set(dev);
        if (rslt != MMC5983MA_OK) return rslt;
    }

    dev->ctrl2_shadow = 0;
    if (cfg->odr != MMC5983MA_ODR_ONESHOT) {
        dev->ctrl2_shadow |= (uint8_t)(cfg->odr & MMC5983MA_CTRL2_CM_FREQ_MASK);
        dev->ctrl2_shadow |= MMC5983MA_CTRL2_CMM_EN;

        if (cfg->periodic_set && cfg->auto_set_reset) {
            dev->ctrl2_shadow |= (uint8_t)((cfg->prd_set << MMC5983MA_CTRL2_PRD_SET_POS) &
                                           MMC5983MA_CTRL2_PRD_SET_MASK);
            dev->ctrl2_shadow |= MMC5983MA_CTRL2_EN_PRD_SET;
        }
    }

    return mmc5983ma_set_reg(dev, MMC5983MA_REG_CONTROL2, dev->ctrl2_shadow);
}

int8_t mmc5983ma_data_ready(mmc5983ma_dev *dev, bool *ready) {
    uint8_t status = 0;

    int8_t rslt = mmc5983ma_null_check(dev);
    if (rslt != MMC5983MA_OK) return rslt;
    if (ready == NULL) return MMC5983MA_E_NULL_PTR;

    rslt = mmc5983ma_get_reg(dev, MMC5983MA_REG_STATUS, &status, 1);
    if (rslt != MMC5983MA_OK) return rslt;

    *ready = (status & MMC5983MA_STATUS_MEAS_M_DONE) != 0;
    return MMC5983MA_OK;
}

int8_t mmc5983ma_read_data(mmc5983ma_dev *dev, mmc5983ma_data *data) {
    int8_t rslt = mmc5983ma_null_check(dev);
    if (rslt != MMC5983MA_OK) return rslt;
    if (data == NULL) return MMC5983MA_E_NULL_PTR;

    if (dev->config.odr == MMC5983MA_ODR_ONESHOT) {
        rslt = mmc5983ma_measure_raw(dev, data->raw);
        if (rslt != MMC5983MA_OK) return rslt;
    } else {
        uint8_t frame[MMC5983MA_XYZ_FRAME_LEN];

        rslt = mmc5983ma_get_reg(dev, MMC5983MA_REG_XOUT0, frame, MMC5983MA_XYZ_FRAME_LEN);
        if (rslt != MMC5983MA_OK) return rslt;

        mmc5983ma_decode_xyz(frame, data->raw);

        rslt = mmc5983ma_set_reg(dev, MMC5983MA_REG_STATUS, MMC5983MA_STATUS_MEAS_M_DONE);
        if (rslt != MMC5983MA_OK) return rslt;
    }

    for (uint8_t i = 0; i < 3; i++) {
        data->gauss[i] = ((double)data->raw[i] - dev->zero_counts[i]) / MMC5983MA_COUNTS_PER_GAUSS;
    }

    return MMC5983MA_OK;
}

int8_t mmc5983ma_read_temperature(mmc5983ma_dev *dev, double *temp_c) {
    uint8_t status = 0;
    uint8_t tout = 0;

    int8_t rslt = mmc5983ma_null_check(dev);
    if (rslt != MMC5983MA_OK) return rslt;
    if (temp_c == NULL) return MMC5983MA_E_NULL_PTR;

    rslt = mmc5983ma_command(dev, MMC5983MA_CTRL0_TM_T);
    if (rslt != MMC5983MA_OK) return rslt;

    for (uint32_t waited = 0; waited <= MMC5983MA_MEAS_TIMEOUT_MS; waited++) {
        rslt = mmc5983ma_get_reg(dev, MMC5983MA_REG_STATUS, &status, 1);
        if (rslt != MMC5983MA_OK) return rslt;

        if (status & MMC5983MA_STATUS_MEAS_T_DONE) {
            rslt = mmc5983ma_set_reg(dev, MMC5983MA_REG_STATUS, MMC5983MA_STATUS_MEAS_T_DONE);
            if (rslt != MMC5983MA_OK) return rslt;

            rslt = mmc5983ma_get_reg(dev, MMC5983MA_REG_TOUT, &tout, 1);
            if (rslt != MMC5983MA_OK) return rslt;

            *temp_c = MMC5983MA_TEMP_C_OFFSET + ((double)tout * MMC5983MA_TEMP_C_PER_COUNT);
            return MMC5983MA_OK;
        }

        dev->delay_ms(1, dev->intf_ptr);
    }

    return MMC5983MA_E_TIMEOUT;
}
