#include "icm40609_stm32.h"
#include "icm40609_regs.h"
#include <string.h>
#ifdef FREERTOS_ENABLED
#include "cmsis_os.h"
#endif

#ifdef FREERTOS_ENABLED
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#endif

#define DMA_BUF_LEN 32u

/* D2 SRAM (.dma_buffer, see icm40609_dma_linker_snippet.ld), made non-cacheable
 * by icm40609_stm32_config_dma_mpu(). DMA1/DMA2 cannot reach DTCM. */
static uint8_t s_tx[DMA_BUF_LEN] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_rx[DMA_BUF_LEN] __attribute__((section(".dma_buffer"), aligned(32)));

static inline void cs_low (icm40609_stm32_t *p) { HAL_GPIO_WritePin(p->cs_port, p->cs_pin, GPIO_PIN_RESET); }
static inline void cs_high(icm40609_stm32_t *p) { HAL_GPIO_WritePin(p->cs_port, p->cs_pin, GPIO_PIN_SET);   }

/* ---------------- DWT ---------------- */

static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55;              /* unlock on Cortex-M7 */
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t icm40609_stm32_cycles(void) { return DWT->CYCCNT; }

static void dwt_delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000u);
    while ((uint32_t)(DWT->CYCCNT - start) < ticks) { }
}

/* ---------------- MPU ---------------- */

/* First 32 KB of D2 SRAM (0x30000000) as normal, non-cacheable memory. */
void icm40609_stm32_config_dma_mpu(void)
{
    MPU_Region_InitTypeDef r = {0};
    HAL_MPU_Disable();
    r.Enable           = MPU_REGION_ENABLE;
    r.Number           = MPU_REGION_NUMBER1;   /* pick a free region number */
    r.BaseAddress      = 0x30000000;
    r.Size             = MPU_REGION_SIZE_32KB;
    r.SubRegionDisable = 0x00;
    r.TypeExtField     = MPU_TEX_LEVEL1;
    r.AccessPermission = MPU_REGION_FULL_ACCESS;
    r.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
    r.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;
    r.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
    r.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&r);
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/* ---------------- bus ---------------- */

static int port_spi_txrx(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len)
{
    icm40609_stm32_t *p = ctx;
    cs_low(p);
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(p->hspi, (uint8_t *)tx, rx, (uint16_t)len, p->timeout_ms);
    cs_high(p);
    return st == HAL_OK ? 0 : -1;
}

static void port_delay_us(void *ctx, uint32_t us) { (void)ctx; dwt_delay_us(us); }

static void port_delay_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    #ifdef FREERTOS_ENABLED
        osDelay(ms);
    #else
        HAL_Delay(ms);
    #endif
}

void icm40609_stm32_init(icm40609_stm32_t *p, SPI_HandleTypeDef *hspi,
                         GPIO_TypeDef *cs_port, uint16_t cs_pin, icm40609_bus_t *bus)
{
    memset(p, 0, sizeof *p);
    p->hspi = hspi; p->cs_port = cs_port; p->cs_pin = cs_pin; p->timeout_ms = 10;
    cs_high(p);
    dwt_init();
    bus->spi_txrx = port_spi_txrx;
    bus->delay_us = port_delay_us;
    bus->delay_ms = port_delay_ms;
    bus->ctx      = p;
}

/* ---------------- DMA ---------------- */

int icm40609_stm32_read_dma(icm40609_stm32_t *p, uint8_t reg, size_t len,
                            icm40609_dma_done_cb_t cb, void *user)
{
    if (p->dma_busy || len == 0 || len + 1 > DMA_BUF_LEN) return -1;
    p->dma_busy = 1; p->dma_len = len; p->dma_cb = cb; p->dma_user = user;
    memset(s_tx, 0, len + 1);
    s_tx[0] = reg | ICM40609_SPI_READ_FLAG;
    cs_low(p);
    if (HAL_SPI_TransmitReceive_DMA(p->hspi, s_tx, s_rx, (uint16_t)(len + 1)) != HAL_OK) {
        cs_high(p); p->dma_busy = 0; return -1;
    }
    return 0;
}

/* Deassert CS only after the transfer completes, not right after starting it. */
void icm40609_stm32_on_spi_done(icm40609_stm32_t *p, SPI_HandleTypeDef *hspi, bool ok)
{
    if (hspi != p->hspi || !p->dma_busy) return;
    cs_high(p);
    p->dma_busy = 0;
    if (ok && p->dma_cb) p->dma_cb(&s_rx[1], p->dma_len, p->dma_user);
}
