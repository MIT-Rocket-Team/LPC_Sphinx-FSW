#ifndef __ALG_RADIO_SEND_H__
#define __ALG_RADIO_SEND_H__
#include "algorithm.h"
#include "sphinx_data.h"

void packetize_sensor_data(SphinxData *data, sensor_data_telemetry *packet);

#endif // __ALG_RADIO_SEND_H__