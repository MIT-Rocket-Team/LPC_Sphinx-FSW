#include "icm40609_imu.h"
#include "icm40609_regs.h"

static icm40609_stm32_t  s_port;
static icm40609_t        s_imu;

static icm40609_raw_t    s_latest_raw;
static uint32_t          s_latest_ts;
static uint32_t          s_pending_ts;
static volatile uint8_t  s_have_sample;
static volatile uint32_t s_dropped;

icm40609_status_t icm40609_imu_init(SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port,
                                    uint16_t cs_pin, const icm40609_config_t *cfg)
{
    static const icm40609_config_t defaults = {
        .accel_fs = ICM40609_ACCEL_FS_16G, .gyro_fs = ICM40609_GYRO_FS_2000DPS,
        .accel_odr = ICM40609_ODR_1KHZ,    .gyro_odr = ICM40609_ODR_1KHZ,
        .enable_int1_drdy = true,
    };
    icm40609_bus_t bus;
    icm40609_stm32_init(&s_port, hspi, cs_port, cs_pin, &bus);
    return icm40609_init(&s_imu, &bus, cfg ? cfg : &defaults);
}

icm40609_status_t icm40609_imu_poll(icm40609_sample_t *out)
{
    icm40609_raw_t raw;
    icm40609_status_t s;
    if (s_port.dma_busy) return ICM40609_ERR_BUSY;
    s = icm40609_read_raw(&s_imu, &raw);
    if (s == ICM40609_OK) icm40609_scale(&s_imu, &raw, out);
    return s;
}

static void on_dma_done(const uint8_t *data, size_t len, void *user)
{
    (void)len; (void)user;
    icm40609_parse_burst(data, &s_latest_raw);   /* 14 bytes: cheap enough for the callback */
    s_latest_ts   = s_pending_ts;
    s_have_sample = 1;
}

/* Keep this short: timestamp, then kick DMA. */
void icm40609_imu_on_int1_exti(void)
{
    s_pending_ts = icm40609_stm32_cycles();
    if (icm40609_stm32_read_dma(&s_port, ICM40609_REG_TEMP_DATA1, 14, on_dma_done, NULL) != 0)
        s_dropped++;
}

bool icm40609_imu_get_latest(icm40609_sample_t *out, uint32_t *ts_cycles)
{
    icm40609_raw_t raw;
    uint32_t ts;
    bool have;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    have = s_have_sample;
    raw  = s_latest_raw;
    ts   = s_latest_ts;
    s_have_sample = 0;
    __set_PRIMASK(primask);
    if (!have) return false;
    icm40609_scale(&s_imu, &raw, out);
    if (ts_cycles) *ts_cycles = ts;
    return true;
}

uint32_t icm40609_imu_dropped(void) { return s_dropped; }

/* If other SPI devices also use these HAL callbacks, delete these two and call
 * icm40609_stm32_on_spi_done() from your combined callbacks instead. */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *h) { icm40609_stm32_on_spi_done(&s_port, h, true);  }
void HAL_SPI_ErrorCallback   (SPI_HandleTypeDef *h) { icm40609_stm32_on_spi_done(&s_port, h, false); }
