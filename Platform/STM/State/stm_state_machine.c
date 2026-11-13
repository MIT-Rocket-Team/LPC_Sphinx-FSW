#include "stm_state_machine.h"
#include "FreeRTOS.h"
#include "task.h"
#include "states_transitions.h"

void stm_state_machine_init(StmStateMachine *sm) {
    if (sm == NULL) {
        return;
    }

    sm->current_state = NULL;
    sm->next_state = NULL;
    sm->runtime = NULL;
    sm->active_workers = 0;
    sm->transitioning = false;
    sm->mutex = osMutexNew(NULL);
}

void stm_state_machine_request_transition(StmStateMachine *sm, State *next) {
    if (sm == NULL || next == NULL) {
        return;
    }

    osMutexAcquire(sm->mutex, osWaitForever);
    sm->next_state = next;
    osMutexRelease(sm->mutex);
}

State* stm_state_machine_get_state(StmStateMachine *sm) {
    return sm->current_state; 
}

void stm_state_machine_master_loop(StmStateMachine *sm) {
    State *next = NULL;

    if (sm == NULL) {
        return;
    }

    State* potential_next_state = state_check_for_transitions(sm->runtime, sm->current_state);
    if (potential_next_state != NULL) {
        stm_state_machine_request_transition(sm, potential_next_state);
    }

    osMutexAcquire(sm->mutex, osWaitForever);
    next = sm->next_state;

    if (next == NULL) {
        osMutexRelease(sm->mutex);
        return;
    }

    sm->next_state = NULL;
    sm->transitioning = true;
    osMutexRelease(sm->mutex);

    while (1) {
        osMutexAcquire(sm->mutex, osWaitForever);
        bool done = (sm->active_workers == 0);
        osMutexRelease(sm->mutex);

        if (done) {
            break;
        }

        // block so workers at any priority can finish their pass
        osDelay(1);
    }

    if (sm->current_state != NULL) {
        state_stop(sm->runtime, sm->current_state);
    }

    sm->current_state = next;
    sm->runtime->state_start_time = sm->runtime->io->get_time_ms();

    if (sm->current_state != NULL) {
        state_start(sm->runtime, sm->current_state);
    }

    osMutexAcquire(sm->mutex, osWaitForever);
    sm->transitioning = false;
    osMutexRelease(sm->mutex);
}

void stm_state_machine_worker_loop(StmStateMachine *sm, ThreadIdx thread_idx) {
    State *state = NULL;

    if (sm == NULL) {
        return;
    }

    osMutexAcquire(sm->mutex, osWaitForever);

    if (!sm->transitioning) {
        state = sm->current_state;

        if (state != NULL) {
            sm->active_workers++;
        }
    }

    osMutexRelease(sm->mutex);

    if (state != NULL) {
        state_loop(sm->runtime, thread_idx, state);

        osMutexAcquire(sm->mutex, osWaitForever);
        sm->active_workers--;
        osMutexRelease(sm->mutex);
    }
}


void stm_state_machine_thread(void *argument)
{
    StmThreadConfig *config = (StmThreadConfig *)argument;

    const TickType_t period = pdMS_TO_TICKS(config->period_ms);
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        stm_state_machine_worker_loop(config->ctx, config->thread_idx);
        // advances last_wake by one period each call (fixed-rate, no drift);
        // if a pass overruns, it returns immediately and catches up
        vTaskDelayUntil(&last_wake, period);
    }
}

void stm_state_machine_master_thread(void *argument)
{
    StmStateMachine *sm = (StmStateMachine *)argument;

    const TickType_t period = pdMS_TO_TICKS(10);
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        stm_state_machine_master_loop(sm);
        vTaskDelayUntil(&last_wake, period);
    }
}