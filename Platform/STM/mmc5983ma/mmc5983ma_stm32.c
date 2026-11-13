#include "mmc5983ma_stm32.h"
#include "spi_bus.h"

static I2C_HandleTypeDef *_mmc5983ma_i2c_port = NULL;

static SPI_HandleTypeDef *_mmc5983ma_spi_port = NULL;
static GPIO_TypeDef *_mmc5983ma_cs_port = NULL;
static uint16_t _mmc5983ma_cs_pin = 0;

void mmc5983ma_assignI2C(I2C_HandleTypeDef *hi2c_device) {
    _mmc5983ma_i2c_port = hi2c_device;
}

void mmc5983ma_assignSPI(SPI_HandleTypeDef *hspi_device, GPIO_TypeDef *cs_port, uint16_t cs_pin) {
    _mmc5983ma_spi_port = hspi_device;
    _mmc5983ma_cs_port = cs_port;
    _mmc5983ma_cs_pin = cs_pin;

    if (_mmc5983ma_cs_port != NULL) {
        HAL_GPIO_WritePin(_mmc5983ma_cs_port, _mmc5983ma_cs_pin, GPIO_PIN_SET);
    }
}

int8_t mmc5983ma_i2c_read(uint8_t reg_addr, uint8_t *read_data, uint32_t len, void *intf_ptr) {
    if (_mmc5983ma_i2c_port == NULL) return MMC5983MA_E_NULL_PTR;

    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(
        _mmc5983ma_i2c_port, MMC5983MA_I2C_ADDR << 1, &reg_addr, 1, MMC5983MA_I2C_TIMEOUT_MS);
    if (status != HAL_OK) return MMC5983MA_E_COM_FAIL;

    status = HAL_I2C_Master_Receive(
        _mmc5983ma_i2c_port, MMC5983MA_I2C_ADDR << 1, read_data, len, MMC5983MA_I2C_TIMEOUT_MS);
    if (status != HAL_OK) return MMC5983MA_E_COM_FAIL;

    return MMC5983MA_OK;
}

int8_t mmc5983ma_i2c_write(uint8_t reg_addr, const uint8_t *write_data, uint32_t len, void *intf_ptr) {
    uint8_t txdata[MMC5983MA_MAX_XFER_LEN];

    if (_mmc5983ma_i2c_port == NULL) return MMC5983MA_E_NULL_PTR;
    if (len + 1 > MMC5983MA_MAX_XFER_LEN) return MMC5983MA_E_INVALID_CONFIG;

    txdata[0] = reg_addr;
    for (uint32_t i = 0; i < len; i++) {
        txdata[1 + i] = write_data[i];
    }

    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(
        _mmc5983ma_i2c_port, MMC5983MA_I2C_ADDR << 1, txdata, len + 1, MMC5983MA_I2C_TIMEOUT_MS);
    if (status != HAL_OK) return MMC5983MA_E_COM_FAIL;

    return MMC5983MA_OK;
}

static void mmc5983ma_cs_select(void) {
    HAL_GPIO_WritePin(_mmc5983ma_cs_port, _mmc5983ma_cs_pin, GPIO_PIN_RESET);
}

static void mmc5983ma_cs_deselect(void) {
    HAL_GPIO_WritePin(_mmc5983ma_cs_port, _mmc5983ma_cs_pin, GPIO_PIN_SET);
}

int8_t mmc5983ma_spi_read(uint8_t reg_addr, uint8_t *read_data, uint32_t len, void *intf_ptr) {
    uint8_t cmd = (uint8_t)((reg_addr & MMC5983MA_SPI_ADDR_MASK) | MMC5983MA_SPI_READ_BIT);

    if (_mmc5983ma_spi_port == NULL || _mmc5983ma_cs_port == NULL) return MMC5983MA_E_NULL_PTR;

    if (!spi_bus_lock()) return MMC5983MA_E_COM_FAIL;
    mmc5983ma_cs_select();

    HAL_StatusTypeDef status =
        HAL_SPI_Transmit(_mmc5983ma_spi_port, &cmd, 1, MMC5983MA_SPI_TIMEOUT_MS);
    if (status == HAL_OK) {
        status = HAL_SPI_Receive(_mmc5983ma_spi_port, read_data, len, MMC5983MA_SPI_TIMEOUT_MS);
    }

    mmc5983ma_cs_deselect();
    spi_bus_unlock();

    return (status == HAL_OK) ? MMC5983MA_OK : MMC5983MA_E_COM_FAIL;
}

int8_t mmc5983ma_spi_write(uint8_t reg_addr, const uint8_t *write_data, uint32_t len, void *intf_ptr) {
    uint8_t txdata[MMC5983MA_MAX_XFER_LEN];

    if (_mmc5983ma_spi_port == NULL || _mmc5983ma_cs_port == NULL) return MMC5983MA_E_NULL_PTR;
    if (len + 1 > MMC5983MA_MAX_XFER_LEN) return MMC5983MA_E_INVALID_CONFIG;

    txdata[0] = (uint8_t)(reg_addr & MMC5983MA_SPI_ADDR_MASK);
    for (uint32_t i = 0; i < len; i++) {
        txdata[1 + i] = write_data[i];
    }

    if (!spi_bus_lock()) return MMC5983MA_E_COM_FAIL;
    mmc5983ma_cs_select();
    HAL_StatusTypeDef status =
        HAL_SPI_Transmit(_mmc5983ma_spi_port, txdata, len + 1, MMC5983MA_SPI_TIMEOUT_MS);
    mmc5983ma_cs_deselect();
    spi_bus_unlock();

    return (status == HAL_OK) ? MMC5983MA_OK : MMC5983MA_E_COM_FAIL;
}

void mmc5983ma_delay_ms(uint32_t period_ms, void *intf_ptr) {
#ifdef FREERTOS_ENABLED
    if (osKernelGetState() == osKernelRunning) {
        osDelay(period_ms);
        return;
    }
#endif
    HAL_Delay(period_ms);
}
