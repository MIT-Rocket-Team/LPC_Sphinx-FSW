#include "rfm95w_drv.h"
#include <string.h>

/* SX1276/RFM95 LoRa registers, supplied datasheet section 6.3. */
enum { FIFO=0x00, OP=0x01, FRF=0x06, PA=0x09, OCP=0x0b, LNA=0x0c,
       PTR=0x0d, TX_BASE=0x0e, RX_BASE=0x0f, RX_ADDR=0x10, IRQ_MASK=0x11,
       IRQ=0x12, RX_BYTES=0x13, HOP=0x1c, MODEM1=0x1d, MODEM2=0x1e,
       PREAMBLE=0x20, LENGTH=0x22, MAX_LENGTH=0x23, HOP_PERIOD=0x24,
       MODEM3=0x26, SYNC=0x39, DIO=0x40, VERSION=0x42, PA_DAC=0x4d };
enum { SLEEP=0x80, STANDBY=0x81, TX=0x83, RX=0x85,
       RX_DONE=0x40, CRC_ERROR=0x20, TX_DONE=0x08, HEADER=8 };
#define SPI_TIMEOUT_MS 10u
static RadioConfig cfg;
static bool ready, pending, binding_locked;
static RadioConfig binding;
static uint16_t next_sequence;
static uint32_t tx_started;
static const uint8_t tx_link = RADIO_BOARD_GROUND ? 1 : 2;
static const uint8_t rx_link = RADIO_BOARD_GROUND ? 2 : 1;

static bool transfer(const RadioHardware *hw, uint8_t reg, uint8_t *bytes,
                     size_t length, bool write) {
    uint8_t address = write ? (uint8_t)(reg | 0x80) : (uint8_t)(reg & 0x7f);
    HAL_GPIO_WritePin(hw->cs_port, hw->cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef result = HAL_SPI_Transmit(hw->spi, &address, 1, SPI_TIMEOUT_MS);
    if (result == HAL_OK) {
        if (write) result = HAL_SPI_Transmit(hw->spi, bytes, (uint16_t)length, SPI_TIMEOUT_MS);
        else {
            /* Clock known dummy bytes, independent of HAL receive behavior. */
            uint8_t dummy[255] = {0};
            result = HAL_SPI_TransmitReceive(hw->spi, dummy, bytes, (uint16_t)length, SPI_TIMEOUT_MS);
        }
    }
    HAL_GPIO_WritePin(hw->cs_port, hw->cs_pin, GPIO_PIN_SET);
    return result == HAL_OK;
}
static bool put(const RadioHardware *hw, uint8_t reg, uint8_t value) {
    return transfer(hw, reg, &value, 1, true);
}
static bool get(const RadioHardware *hw, uint8_t reg, uint8_t *value) {
    return transfer(hw, reg, value, 1, false);
}
static RadioStatus io_failure(void) {
    /* Best effort stop TX; mark unavailable even if SPI recovery fails. */
    (void)put(&cfg.tx, OP, STANDBY);
    ready = false;
    pending = false;
    return RADIO_IO;
}
static bool valid_hw(const RadioHardware *hw) {
    return hw->spi && hw->cs_port && hw->reset_port && hw->cs_pin &&
           !(hw->cs_pin & (hw->cs_pin-1)) && hw->reset_pin &&
           !(hw->reset_pin & (hw->reset_pin-1));
}
static bool same_pin(GPIO_TypeDef *a, uint16_t ap, GPIO_TypeDef *b, uint16_t bp) {
    return a == b && ap == bp;
}
static bool same_hw(const RadioHardware *a, const RadioHardware *b) {
    return a->spi == b->spi && same_pin(a->cs_port, a->cs_pin, b->cs_port, b->cs_pin) &&
           same_pin(a->reset_port, a->reset_pin, b->reset_port, b->reset_pin);
}
static bool configure(const RadioHardware *hw, uint32_t hz, bool tx) {
    uint8_t value;
    HAL_GPIO_WritePin(hw->reset_port, hw->reset_pin, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(hw->reset_port, hw->reset_pin, GPIO_PIN_SET);
    HAL_Delay(5);
    if (!get(hw, VERSION, &value) || value != 0x12) return false;
    /* LongRangeMode can only change in sleep. First enter FSK sleep. */
    if (!put(hw, OP, 0x00) || !put(hw, OP, SLEEP)) return false;
    HAL_Delay(1);
    if (!get(hw, OP, &value) || value != SLEEP) return false;
    uint32_t frf = (uint32_t)(((uint64_t)hz << 19) / 32000000u);
    uint8_t frequency[] = {(uint8_t)(frf >> 16), (uint8_t)(frf >> 8), (uint8_t)frf};
    if (!transfer(hw, FRF, frequency, 3, true) ||
        !put(hw, TX_BASE, 0) || !put(hw, RX_BASE, 0) ||
        !put(hw, PTR, 0) || !put(hw, MODEM1, 0x72) || /* BW125, CR4/5, explicit */
        !put(hw, MODEM2, 0x74) || /* SF7, payload CRC enabled */
        !put(hw, MODEM3, 0x04) || /* AGC, no low data rate optimize */
        !put(hw, PREAMBLE, 0) || !put(hw, PREAMBLE+1, 8) ||
        !put(hw, MAX_LENGTH, 255) || !put(hw, HOP_PERIOD, 0) ||
        !put(hw, SYNC, 0x12) || !put(hw, LNA, 0x23) ||
        !put(hw, IRQ_MASK, 0) || !put(hw, IRQ, 0xff) ||
        !put(hw, DIO, tx ? 0x40 : 0x00)) return false;
    if (tx && (!put(hw, PA_DAC, 0x84) || !put(hw, OCP, 0x2b) ||
               !put(hw, PA, (uint8_t)(0x80 | (cfg.tx_power_dbm-2))))) return false;
    return put(hw, OP, tx ? STANDBY : RX);
}
RadioStatus RadioInit(const RadioConfig *config) {
    if (ready || pending) return RADIO_BUSY;
    if (!config || !valid_hw(&config->tx) || !valid_hw(&config->rx) ||
        config->uplink_hz < 902000000u || config->uplink_hz > 928000000u ||
        config->downlink_hz < 902000000u || config->downlink_hz > 928000000u ||
        config->tx_power_dbm < 2 || config->tx_power_dbm > 17) return RADIO_INVALID;
    /* Prevent aliasing any CS or reset line, even on separate SPI buses. */
    GPIO_TypeDef *ports[] = {config->tx.cs_port, config->tx.reset_port,
                            config->rx.cs_port, config->rx.reset_port};
    uint16_t pins[] = {config->tx.cs_pin, config->tx.reset_pin,
                       config->rx.cs_pin, config->rx.reset_pin};
    for (unsigned i=0; i<4; ++i)
        for (unsigned j=i+1; j<4; ++j)
            if (same_pin(ports[i], pins[i], ports[j], pins[j])) return RADIO_INVALID;
    uint32_t separation = config->uplink_hz > config->downlink_hz ?
        config->uplink_hz-config->downlink_hz : config->downlink_hz-config->uplink_hz;
    if (separation < 1000000u) return RADIO_INVALID;
    if (binding_locked && (!same_hw(&binding.tx, &config->tx) ||
                           !same_hw(&binding.rx, &config->rx))) return RADIO_INVALID;
    binding = *config;
    binding_locked = true;
    cfg = *config;
    HAL_GPIO_WritePin(cfg.tx.cs_port, cfg.tx.cs_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(cfg.rx.cs_port, cfg.rx.cs_pin, GPIO_PIN_SET);
    if (!configure(&cfg.tx, RADIO_BOARD_GROUND ? cfg.uplink_hz : cfg.downlink_hz, true) ||
        !configure(&cfg.rx, RADIO_BOARD_GROUND ? cfg.downlink_hz : cfg.uplink_hz, false))
        return io_failure();
    next_sequence = 0;
    ready = true;
    return RADIO_OK;
}
bool RadioReady(void) { return ready; }
RadioStatus RadioPoll(void) {
    uint8_t flags;
    if (!ready) return RADIO_NOT_READY;
    if (!pending) return RADIO_EMPTY;
    if (!get(&cfg.tx, IRQ, &flags)) return io_failure();
    if (flags & TX_DONE) {
        if (!put(&cfg.tx, OP, STANDBY) || !put(&cfg.tx, IRQ, TX_DONE)) return io_failure();
        pending = false;
        return RADIO_OK;
    }
    if ((uint32_t)(HAL_GetTick()-tx_started) >= RADIO_TX_TIMEOUT_MS) {
        if (!put(&cfg.tx, OP, STANDBY) || !put(&cfg.tx, IRQ, 0xff)) return io_failure();
        pending = false;
        return RADIO_TIMEOUT;
    }
    return RADIO_BUSY;
}
RadioStatus RadioWrite(const uint8_t *data, size_t length) {
    if (!ready) return RADIO_NOT_READY;
    if (!data || !length || length > RADIO_MAX_DATA) return RADIO_INVALID;
    if (pending) return RADIO_BUSY;
    uint8_t frame[255] = {0x53, 0x58, 1, tx_link,
        (uint8_t)(next_sequence >> 8), (uint8_t)next_sequence, (uint8_t)length, 0};
    memcpy(frame+HEADER, data, length);
    if (!put(&cfg.tx, OP, STANDBY) || !put(&cfg.tx, IRQ, 0xff) ||
        !put(&cfg.tx, PTR, 0) || !transfer(&cfg.tx, FIFO, frame, length+HEADER, true) ||
        !put(&cfg.tx, LENGTH, (uint8_t)(length+HEADER)) || !put(&cfg.tx, OP, TX))
        return io_failure();
    ++next_sequence;
    tx_started = HAL_GetTick();
    pending = true;
    return RADIO_OK;
}
RadioStatus RadioRead(uint8_t *data, size_t capacity, size_t *length, uint16_t *sequence) {
    uint8_t flags, size, address, hop, frame[255];
    if (length) *length = 0;
    if (!ready) return RADIO_NOT_READY;
    if (!data || !length) return RADIO_INVALID;
    if (!get(&cfg.rx, IRQ, &flags)) return io_failure();
    if (!(flags & RX_DONE)) {
        if ((flags & CRC_ERROR) && !put(&cfg.rx, IRQ, flags)) return io_failure();
        return RADIO_EMPTY;
    }
    /* Freeze FIFO while copying; restore continuous RX on every packet path. */
    if (!put(&cfg.rx, OP, STANDBY) || !get(&cfg.rx, HOP, &hop) ||
        !get(&cfg.rx, RX_BYTES, &size) || !get(&cfg.rx, RX_ADDR, &address)) return io_failure();
    RadioStatus result = RADIO_OK;
    if ((flags & CRC_ERROR) || !(hop & 0x40)) result = RADIO_CRC;
    else if (size <= HEADER) result = RADIO_FRAME;
    else if (!put(&cfg.rx, PTR, address) || !transfer(&cfg.rx, FIFO, frame, size, false))
        return io_failure();
    if (!put(&cfg.rx, IRQ, 0xff) || !put(&cfg.rx, OP, RX)) return io_failure();
    if (result != RADIO_OK) return result;
    if (frame[0]!=0x53 || frame[1]!=0x58 || frame[2]!=1 || frame[3]!=rx_link ||
        frame[6]!=size-HEADER || frame[7]!=0) return RADIO_FRAME;
    *length = size-HEADER;
    if (capacity < *length) return RADIO_CAPACITY;
    memcpy(data, frame+HEADER, *length);
    if (sequence) *sequence = (uint16_t)((uint16_t)frame[4]<<8 | frame[5]);
    return RADIO_OK;
}
