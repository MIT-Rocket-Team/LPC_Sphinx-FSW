#include "states_transitions.h"
#include "states_config.h"


static uint32_t getTimeElapsed(PlatformRuntime *runtime) {
    return runtime->io->get_time_ms() - runtime->state_start_time;
}


static double eigenangle(void) {
    VehicleState* s = (VehicleState*) sphinx_data.state_est;
    double q[4] = { s->qw, s->qx, s->qy, s->qz };
    quaternion_norm(q);                                   // q = [w, v]
    double v = sqrt(q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);  // |v| = sin(theta/2)
    return 2.0 * atan2(v, fabs(q[0])) * RAD_TO_DEG;                    // w = cos(theta/2)
}

State* state_check_for_transitions(PlatformRuntime *runtime, State *curState) {
    if (curState == NULL) return &idle_state;
    // if (state_equal(curState, STATE_FLIGHT)) {}

    State *next = NULL; 

    if (state_equal(curState, STATE_ASCENT) && sphinx_data.state_est->px > 50) {
        next = &hover;
    }

    // Propeller tests
    if (state_equal(curState, STATE_PROPELLER_ONE_TEST) && getTimeElapsed(runtime) > 2000) {
        next = &idle_state;
    }
    
    if (state_equal(curState, STATE_PROPELLER_TWO_TEST) && getTimeElapsed(runtime) > 2000) {
        next = &idle_state;
    }

    // ASCENT
    if(state_equal(curState, STATE_ASCENT) && (getTimeElapsed(runtime) > ascent_max_time)){
        next = &abort_state;
    }
    if(state_equal(curState, STATE_ASCENT) && (eigenangle() >= x_axis_eigang_err_thresh)){
        next = &abort_state;
    }

    // HOVER
    if (state_equal(curState, STATE_HOVER) && (getTimeElapsed(runtime) > hover_max_time)){
        next = &primary_descent;
    }
    if(state_equal(curState, STATE_HOVER) && (eigenangle() >= x_axis_eigang_err_thresh)){
        next = &abort_state;
    }
    
    //PRIMARY DESCENT
    if (state_equal(curState, STATE_PRIMARY_DESCENT) && sphinx_data.state_est->px <= terminal_descent_start_alt) {
        next = &terminal_descent;
    }
    if(state_equal(curState, STATE_PRIMARY_DESCENT) && (eigenangle() >= x_axis_eigang_err_thresh)){
        next = &abort_state;
    }

    //TERMINAL DESCENT
    if (state_equal(curState, STATE_TERMINAL_DESCENT) && sphinx_data.state_est->px <= landing_start_alt) {
        next = &landing;
    }
    if(state_equal(curState, STATE_TERMINAL_DESCENT) && (eigenangle() >= x_axis_eigang_err_thresh)){
        next = &abort_state;
    }

    // if (state_equal(curState, STATE_HOVER) && )
    return next;
}
