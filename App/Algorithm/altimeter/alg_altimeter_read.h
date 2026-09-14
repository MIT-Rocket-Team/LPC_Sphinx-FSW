#ifndef __ALG_ALTIMETER_READ_H__
#define __ALG_ALTIMETER_READ_H__

#include "algorithm.h"

void alt_read_init(Algorithm* alg); 

void alt_read_start(Algorithm *self, PlatformRuntime *runtime); 
void alt_read_loop(Algorithm *self, PlatformRuntime *runtime); 
void alt_read_stop(Algorithm *self, PlatformRuntime *runtime); 

#endif