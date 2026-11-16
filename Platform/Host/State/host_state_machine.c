#include "host_state_machine.h"
#include "states_transitions.h"
#include <stdio.h>
#include <time.h>
#include <string.h>


void loop_host_state_machine(HostStateMachine* context) {
    if (context->next_state != NULL) {
        // we have a state to transition to
        if (context->cur_state != NULL) state_stop(context->runtime, context->cur_state);
        context->runtime->state_start_time = context->runtime->io->get_time_ms(); 
        if (context->next_state != NULL) state_start(context->runtime, context->next_state); // redundant but meh
        // set the new state
        context->cur_state = context->next_state; 
        context->next_state = NULL; 
    }
    
    // emulate the STM worker threads (stm_main.c) on sim time: the sim still exchanges
    // a packet every tick, but each thread group only runs once its period has elapsed
    static const struct { ThreadIdx idx; uint32_t period_ms; } threads[] = {
        { THREAD_100HZ, 10 }, { THREAD_50HZ, 20 }, { THREAD_30HZ, 33 },   // STM priority order;
        { THREAD_20HZ, 50 }, { THREAD_10HZ, 100 }, { THREAD_RADIO_RECV, 100 }, { THREAD_RADIO_SEND, RADIO_SEND_THREAD_PERIOD }, // periods match stm_main.c
    };
    static uint32_t next_run_ms[THREAD_COUNT];
    static uint32_t last_now_ms;
    uint32_t now = context->runtime->io->get_time_ms();
    if (now < last_now_ms) memset(next_run_ms, 0, sizeof(next_run_ms));   // sim restarted
    last_now_ms = now;

    for (size_t i = 0; context->cur_state != NULL && i < sizeof(threads) / sizeof(threads[0]); i++) {
        if (now < next_run_ms[threads[i].idx]) continue;
        next_run_ms[threads[i].idx] = now + threads[i].period_ms;
        state_loop(context->runtime, threads[i].idx, context->cur_state);
    }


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