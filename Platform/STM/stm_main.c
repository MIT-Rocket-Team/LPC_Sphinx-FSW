#include "stm_main.h"
#include "platform_runtime.h"
#include "stm_state_machine.h"
#include "states_config.h"

#include "FreeRTOS.h"
#include "task.h"

#include "bmp5_drv.h"
#include "vl53l1x_drv.h"
#include "mmc5983ma_drv.h"

// Everything the RTOS threads reference must outlive stm_main(): main()'s stack
// is reclaimed once osKernelStart() runs (the port resets MSP), so these are static.

// highest-level platform runtime context, providing bindings for everything we need
static PlatformRuntime stm_runtime;

// context for STM state machine operation with RTOS
static StmStateMachine stm_sm;

// IO layer fed into the runtime
#ifdef HIL_SIM
    // TODO: update for sim
    static SphinxIO io = {0};
#else
    static SphinxIO io = {
        .baro_init = bmp5_config,
        .baro_read = bmp5_read_altitude,

        .tof_init = tof_config,
        .tof_read = tof_read_altitude,
        
        .magn_init = mag_config, 
        .magn_read = mag_read_field,

        .tof_init = tof_config,
        .tof_read = tof_read_altitude
    };
#endif

// worker thread configs (thread_idx must match Algorithm.thread_idx)
static StmThreadConfig thread_20hz  = { .ctx = &stm_sm, .thread_idx = THREAD_20HZ,  .period_ms = 50 };
static StmThreadConfig thread_30hz  = { .ctx = &stm_sm, .thread_idx = THREAD_30HZ,  .period_ms = 33 };
static StmThreadConfig thread_50hz  = { .ctx = &stm_sm, .thread_idx = THREAD_50HZ,  .period_ms = 20 };
static StmThreadConfig thread_100hz = { .ctx = &stm_sm, .thread_idx = THREAD_100HZ, .period_ms = 10 };

// ---------------------------------------------------------------------------
// Thread memory: statically allocated so it doesn't depend on configTOTAL_HEAP_SIZE
// (which CubeMX regenerates) and so the linker reports RAM overflow at build time.
// Worker stacks are sized for the EKF updates, which keep several 9x9 double
// matrices (648 B each) on the stack.
// ---------------------------------------------------------------------------
#define WORKER_STACK_BYTES  (8 * 1024)
#define MASTER_STACK_BYTES  (4 * 1024)
#define INIT_STACK_BYTES    (4 * 1024)

#define STM_THREAD(name_, stack_bytes_, prio_)                                      \
    static uint64_t name_##_stack[(stack_bytes_) / sizeof(uint64_t)];              \
    static StaticTask_t name_##_tcb;                                               \
    static const osThreadAttr_t name_##_attr = {                                    \
        .name = #name_,                                                             \
        .cb_mem = &name_##_tcb,   .cb_size = sizeof(name_##_tcb),                   \
        .stack_mem = name_##_stack, .stack_size = sizeof(name_##_stack),            \
        .priority = (prio_),                                                        \
    }

// Rate-monotonic: faster loops get higher priority. All workers sit above the
// CubeMX defaultTask (osPriorityNormal) so it can't starve the control loops.
STM_THREAD(sm_init,    INIT_STACK_BYTES,   osPriorityAboveNormal);
STM_THREAD(sm_master,  MASTER_STACK_BYTES, osPriorityAboveNormal1);
STM_THREAD(sm_w20hz,   WORKER_STACK_BYTES, osPriorityAboveNormal1);
STM_THREAD(sm_w30hz,   WORKER_STACK_BYTES, osPriorityAboveNormal2);
STM_THREAD(sm_w50hz,   WORKER_STACK_BYTES, osPriorityAboveNormal3);
STM_THREAD(sm_w100hz,  WORKER_STACK_BYTES, osPriorityAboveNormal4);

// Runs once the scheduler is up. Sensor init lives here, not in stm_main():
// before osKernelStart(), FreeRTOS keeps interrupts masked after the first
// thread/mutex is created, so the HAL tick is frozen and HAL_Delay()/HAL
// timeouts never expire, and osDelay() is invalid.
static void stm_init_thread(void *argument) {
    (void)argument;

    sphinx_io_init(&io);
    state_setup(&stm_runtime);

    stm_state_machine_request_transition(&stm_sm, &idle_state);

    // master
    osThreadNew(stm_state_machine_master_thread, &stm_sm, &sm_master_attr);

    // workers
    osThreadNew(stm_state_machine_thread, &thread_20hz,  &sm_w20hz_attr);
    osThreadNew(stm_state_machine_thread, &thread_30hz,  &sm_w30hz_attr);
    osThreadNew(stm_state_machine_thread, &thread_50hz,  &sm_w50hz_attr);
    osThreadNew(stm_state_machine_thread, &thread_100hz, &sm_w100hz_attr);

    osThreadExit();
}

// Called from main() after osKernelInitialize() and before osKernelStart().
// Only RTOS object creation happens here; nothing that needs the tick.
void stm_main(void) {
    stm_state_machine_init(&stm_sm);
    stm_sm.runtime = &stm_runtime;

    // configure runtime with state machine context
    stm_runtime.state_machine_ctx = &stm_sm;
    stm_runtime.io = &io;
    stm_runtime.request_transition = (StateTransitionRequestFn)stm_state_machine_request_transition;
    stm_runtime.get_state = (CurrentStateGetFn)stm_state_machine_get_state;
    stm_runtime.enable_threads = true;

    // create new thread which spawns all other threads
    osThreadNew(stm_init_thread, NULL, &sm_init_attr);

    // return to main(), which starts the scheduler
}
