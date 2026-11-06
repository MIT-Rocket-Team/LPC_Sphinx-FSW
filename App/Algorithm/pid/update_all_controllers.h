#ifndef UPDATE_ALL_CONTROLLERS_H
#define UPDATE_ALL_CONTROLLERS_H

#include "states_config.h"
#include "sphinx_data.h"
#include "config.h"

// Interface initialization for state machine dispatch
void update_all_controllers_init(Algorithm *alg);

// Loop callback executed every control cycle
void update_all_controllers_loop(Algorithm *self, PlatformRuntime *runtime);

#endif // ALG_UPDATE_ALL_CONTROLLERS_H
