#include "host_state_machine.h"
#include "states_transitions.h"
#include <stdio.h>
#include <time.h>

static uint32_t host_time_ms(void) {
    return (uint32_t)((clock() * 1000) / CLOCKS_PER_SEC);
}

void loop_host_state_machine(HostStateMachine* context) {
    if (context->next_state != NULL) {
        // we have a state to transition to
        if (context->cur_state != NULL) state_stop(context->runtime, context->cur_state);
        context->runtime->state_start_time = host_time_ms();
        if (context->next_state != NULL) state_start(context->runtime, context->next_state); // redundant but meh
        // set the new state
        context->cur_state = context->next_state; 
        context->next_state = NULL; 
    }
    
    // do the loop step for the current states (thread 0 since we don't have threads enabled here)
    // runs all the algs basically
    if (context->cur_state != NULL) state_loop(context->runtime, THREAD_20HZ, context->cur_state); 


    // after state loop, check for transitions
    State* next = state_check_for_transitions(context->runtime, context->cur_state);
    // printf("next: %d\r\n", next->state_id); 
    if (next != NULL) {
        host_state_machine_request_transition(context, next); 
    }
}

void host_state_machine_request_transition(HostStateMachine* context, State* new_state) {
    context->next_state = new_state; 
}

State* host_state_machine_get_state(HostStateMachine* context) {
    return context->cur_state; 
}