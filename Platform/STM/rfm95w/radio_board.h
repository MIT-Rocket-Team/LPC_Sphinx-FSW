#ifndef RADIO_BOARD_H
#define RADIO_BOARD_H
#include "rfm95w_drv.h"
/* Override this weak hook in board-specific code. Return false if unconfigured. */
bool RadioBoardConfig(RadioConfig *config);
int8_t RadioBoardInit(void);
#endif
