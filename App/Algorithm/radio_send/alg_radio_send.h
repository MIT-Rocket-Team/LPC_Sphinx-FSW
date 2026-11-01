#ifndef __ALG_RADIO_SEND_H__
#define __ALG_RADIO_SEND_H__
#include <algorithm.h>
#include <sphinx_data.h>

void packetize_sensor_data(SphinxData *data, sensor_data_telemetry *packet);

void radio_send_init(Algorithm *alg);
void radio_send_start(Algorithm *self, PlatformRuntime *runtime);
void radio_send_loop(Algorithm *self, PlatformRuntime *runtime);
void radio_send_stop(Algorithm *self, PlatformRuntime *runtime);

#endif // __ALG_RADIO_SEND_H__