#ifndef __ALG_MAGNETOMETER_READ_H__
#define __ALG_MAGNETOMETER_READ_H__

#include "algorithm.h"

void mag_read_init(Algorithm* alg); 

void mag_read_start(Algorithm *self, PlatformRuntime *runtime); 
void mag_read_loop(Algorithm *self, PlatformRuntime *runtime); 
void mag_read_stop(Algorithm *self, PlatformRuntime *runtime); 

#endif
