#ifndef ALG_RADIO_RECEIVE_H
#define ALG_RADIO_RECEIVE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <algorithm.h>
#include <platform_runtime.h>
#include <sphinx_data.h>

bool flight_command_decode(uint8_t raw_command, FlightCommands *command);

void radio_receive_init(Algorithm* alg);
void radio_receive_start(Algorithm *self, PlatformRuntime *runtime);
void radio_receive_loop(Algorithm *self, PlatformRuntime *runtime);
void radio_receive_stop(Algorithm *self, PlatformRuntime *runtime);

#endif