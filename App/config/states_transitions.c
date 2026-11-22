#include "states_transitions.h"
#include "states_config.h"
#include "config.h"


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

static double r_yz_err(void) {
    const VehicleState *s = sphinx_data.state_est;
    const VehicleState *r = sphinx_data.state_ref;
    return hypot(s->py - r->py, s->pz - r->pz);
}



State* state_check_for_transitions(PlatformRuntime *runtime, State *curState) {
    if (curState == NULL) return &idle_state;
    // if (state_equal(curState, STATE_FLIGHT)) {}

    State *next = NULL; 

    switch(curState->state_id) {
        case STATE_IMU_CALIBRATION:
        case STATE_MAGN_CALIBRATION:
        case STATE_BARO_CALIBRATION:
        case STATE_PROPELLER_ONE_TEST:
            if (getTimeElapsed(runtime) > 2000) {
                next = &idle_state; 
            }
            break;

        case STATE_PROPELLER_TWO_TEST:
            if (getTimeElapsed(runtime) > 2000) {
                next = &idle_state;
            }
            break;
        case STATE_ASCENT:
            if(getTimeElapsed(runtime) > ascent_max_time){
                next = &emergency_landing_state;
            }
            if(r_yz_err() > r_yz_err_thresh){
                next = &emergency_landing_state;
            }
            if(eigenangle() >= x_axis_eigang_err_thresh){
                next = &abort_state;
            }
            if (sphinx_data.state_est->px > 50) {
                next = &hover;
            }
            break;
        case STATE_HOVER:
            if (getTimeElapsed(runtime) > hover_max_time && sphinx_data.target_achieved_flag){
                next = &primary_descent;
            }
            if(r_yz_err() > r_yz_err_thresh){
                next = &emergency_landing_state;
            }
            if(eigenangle() >= x_axis_eigang_err_thresh){
                next = &abort_state;
            }
            break;
        case STATE_PRIMARY_DESCENT:
            if (sphinx_data.state_est->px <= terminal_descent_start_alt) {
                next = &terminal_descent;
            }
            if(eigenangle() >= x_axis_eigang_err_thresh){
                next = &abort_state;
            }
            break;
        case STATE_TERMINAL_DESCENT:
            if (sphinx_data.state_est->px <= landing_start_alt) {
                next = &landing;
            }
            if(eigenangle() >= x_axis_eigang_err_thresh){
                next = &abort_state;
            }
            break;
        case STATE_LANDING:
            if(r_yz_err() > r_yz_err_thresh){
                next = &abort_state;
            }
            if(sphinx_data.landing_successful_flag){
                next = &system_safe;
            }
            break;

        case STATE_EMERGENCY_LANDING:
            if(r_yz_err() > r_yz_err_thresh){
                next = &abort_state;
            }
            if(sphinx_data.landing_successful_flag){
                next=&system_safe;
            }
            break;
        }
        
    return next;
}
