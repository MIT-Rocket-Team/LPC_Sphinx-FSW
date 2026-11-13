#ifndef __SPI_BUS_H__
#define __SPI_BUS_H__

#include <stdbool.h>
#include <stm32h7xx_hal.h>

// How long a thread waits for the bus before the transfer fails. The longest
// single hold is a 251-byte radio FIFO burst, about 0.5 ms at 4.75 MHz.
#define SPI_BUS_LOCK_TIMEOUT_MS 5

void spi_bus_init(void);

bool spi_bus_lock();

void spi_bus_unlock();

#endif
