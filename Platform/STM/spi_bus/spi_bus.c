#include "spi_bus.h"

#include <stddef.h>

#ifdef FREERTOS_ENABLED
#include "FreeRTOS.h"
#include "cmsis_os2.h"

extern SPI_HandleTypeDef hspi1;

typedef struct {
    SPI_HandleTypeDef *hspi;
    osMutexId_t lock;
} SpiBus;

static StaticSemaphore_t spi1_lock_mem;
static const osMutexAttr_t spi1_lock_attr = {
    .name = "spi1",
    // Priority inheritance
    .attr_bits = osMutexPrioInherit,
    .cb_mem = &spi1_lock_mem,
    .cb_size = sizeof(spi1_lock_mem),
};

// TODO: if we add more spi busses, make this an array
static SpiBus hspi1_bus = { .hspi = &hspi1, .lock = NULL };

void spi_bus_init(void) {
    hspi1_bus.lock = osMutexNew(&spi1_lock_attr);
}

bool spi_bus_lock() {
    osMutexId_t lock = hspi1_bus.lock; 

    return osMutexAcquire(lock, pdMS_TO_TICKS(SPI_BUS_LOCK_TIMEOUT_MS)) == osOK;
}

void spi_bus_unlock() {
    osMutexId_t lock = hspi1_bus.lock; 

    if (osMutexGetOwner(lock) == osThreadGetId()) {
        osMutexRelease(lock);
    }
}

#else

void spi_bus_init(void) {}
bool spi_bus_lock(SPI_HandleTypeDef *hspi) { (void)hspi; return true; }
void spi_bus_unlock(SPI_HandleTypeDef *hspi) { (void)hspi; }

#endif
