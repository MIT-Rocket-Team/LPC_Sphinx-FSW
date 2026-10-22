#include "radio_board.h"
__attribute__((weak)) bool RadioBoardConfig(RadioConfig *config) {
    (void)config;
    return false;
}
int8_t RadioBoardInit(void) {
    RadioConfig config = {0};
    if (!RadioBoardConfig(&config)) return RADIO_NOT_READY;
    return (int8_t)RadioInit(&config);
}
