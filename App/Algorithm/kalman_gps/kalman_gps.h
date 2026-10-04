#ifndef __KALMAN_GPS_H__
#define __KALMAN_GPS_H__
#include "algorithm.h"
#include "kalman.h"

// define struct to pass in control_output and system_characteristics to kalman gps 

void gps_read_init(Algorithm* alg, kalman_config* config, kalman_state* state); 


void gps_read_start(Algorithm *self, PlatformRuntime *runtime); 
void gps_read_loop(Algorithm *self, PlatformRuntime *runtime, double latitude, double longitude); 
void gps_read_stop(Algorithm *self, PlatformRuntime *runtime);


#endif