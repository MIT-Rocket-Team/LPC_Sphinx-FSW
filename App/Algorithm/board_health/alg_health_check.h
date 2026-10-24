#ifndef __ALG_HEALTH_CHECK_H__
#define __ALG_HEALTH_CHECK_H__

#include <algorithm.h>

void health_check_init(Algorithm* alg); 

void health_check_start(Algorithm *self, PlatformRuntime *runtime); 
void health_check_loop(Algorithm *self, PlatformRuntime *runtime); 
void health_check_stop(Algorithm *self, PlatformRuntime *runtime); 

#endif