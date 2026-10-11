#ifndef __ALG_RADIO_SEND_H__
#define __ALG_RADIO_SEND_H__

void packetize_sensor_data(SphinxData *data, read_sensor_data_telemetry *packet);
void alg_read_loop(Algorithm *self, PlatformRuntime *runtime) { //TODO: Maybe make new algorithm

#endif // __ALG_RADIO_SEND_H__