#ifndef RFM95W_DRV_H
#define RFM95W_DRV_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "stm32h7xx_hal.h"

/* Build BOTH modules on a board with the same selection. Default: rocket. */
#ifndef RADIO_BOARD_GROUND
#define RADIO_BOARD_GROUND 0
#endif
#if RADIO_BOARD_GROUND != 0 && RADIO_BOARD_GROUND != 1
#error RADIO_BOARD_GROUND must be 0 or 1
#endif
#define RADIO_MAX_DATA 247u
#define RADIO_TX_TIMEOUT_MS 1000u

typedef enum {
    RADIO_OK = 0, RADIO_EMPTY = 1, RADIO_BUSY = 2,
    RADIO_INVALID = -1, RADIO_IO = -2, RADIO_TIMEOUT = -3,
    RADIO_CRC = -4, RADIO_FRAME = -5, RADIO_CAPACITY = -6,
    RADIO_NOT_READY = -7
} RadioStatus;
typedef struct {
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    GPIO_TypeDef *reset_port;
    uint16_t reset_pin;
} RadioHardware;
typedef struct {
    /* Order is physical role, on BOTH boards. Separate CS and reset required. */
    RadioHardware tx, rx;
    uint32_t uplink_hz, downlink_hz;
    uint8_t tx_power_dbm; /* PA_BOOST, 2..17 dBm */
} RadioConfig;
/* Call once after GPIO/SPI initialization. Reinitialization is allowed only
 * after a failure and uses exactly the same physical roles. All calls must be
 * serialized by one task (including other users of either SPI bus). */
RadioStatus RadioInit(const RadioConfig *config);
/* Queues one packet in hardware; does not wait for completion or an ACK. */
RadioStatus RadioWrite(const uint8_t *data, size_t length);
/* Poll every few milliseconds; OK means TxDone, EMPTY means no TX in flight. */
RadioStatus RadioPoll(void);
/* Nonblocking, strips the 8-byte transport header. RX stays in continuous RX.
 * A CAPACITY error consumes the packet and returns required size in length. */
RadioStatus RadioRead(uint8_t *data, size_t capacity, size_t *length,
                      uint16_t *sequence);
bool RadioReady(void);
#endif
