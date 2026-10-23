#ifndef __ALG_HEALTH_CHECK_H__
#define __ALG_HEALTH_CHECK_H__

#include <algorithm.h>

void radio_health_check_init(Algorithm* alg); 

void radio_health_check_start(Algorithm *self, PlatformRuntime *runtime); 
void radio_health_check_loop(Algorithm *self, PlatformRuntime *runtime); 
void radio_health_check_stop(Algorithm *self, PlatformRuntime *runtime); 

#endif