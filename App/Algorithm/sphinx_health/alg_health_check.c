#include "alg_health_check.h"
#include <platform_runtime.h>
#include <sphinx_io.h>
#include <sphinx_data.h>


void health_check_init(Algorithm* alg) {
    alg->start = health_check_start; 
    alg->loop = health_check_loop; 
    alg->stop = health_check_stop;
    // no context, no params 
    alg->context = NULL; 
    alg->params = NULL; 
    alg->thread_idx = 1; 
}

void health_check_start(Algorithm *self, PlatformRuntime *runtime) {}

void health_check_loop(Algorithm *self, PlatformRuntime *runtime) {

    if (runtime->io->health_check_temp) runtime->io->health_check_temp(sphinx_data.fc_health); 

    // Change based on correct parameters
    if (runtime->io->health_check_power_supply_voltage) runtime->io->health_check_power_supply_voltage(sphinx_data.fc_health); 
    if (runtime->io->health_check_servo_voltage) runtime->io->health_check_servo_voltage(sphinx_data.fc_health); 
    if (runtime->io->health_check_logic_voltage) runtime->io->health_check_logic_voltage(sphinx_data.fc_health); 
    if (runtime->io->health_check_overview) runtime->io->health_check_overview(sphinx_data.fc_health); 
    
}

void health_check_stop(Algorithm *self, PlatformRuntime *runtime) {}
