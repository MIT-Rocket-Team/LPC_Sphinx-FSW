#include "states_transitions.h"
#include "states_config.h"

State* state_check_for_transitions(PlatformRuntime *runtime, State *curState) {
    if (curState == NULL) return &idle_state;
    // if (state_equal(curState, STATE_FLIGHT)) {}

    State *next = NULL; 

    if (state_equal(curState, STATE_ASCENT) && sphinx_data.tof_readings->altitude_meters > 50) {
        next = &hover;
    }

    // if (state_equal(curState, STATE_HOVER) && )
    return next;
}