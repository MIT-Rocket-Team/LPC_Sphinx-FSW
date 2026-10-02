#ifndef __KALMAN_GPS_H__
#define __KALMAN_GPS_H__
#include "kalman.h"

void add_gps_input(kalman_config* config, kalman_state* state, double latitude, double longitude);

#endif