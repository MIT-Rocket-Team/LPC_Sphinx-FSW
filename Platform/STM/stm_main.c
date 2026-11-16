#include "stm_main.h"
#include <platform_runtime.h>
#include <stm_state_machine.h>
#include <states_config.h>

#include <bmp5_drv.h>
#include <vl53l1x_drv.h>


#include "FreeRTOS.h"
#include "task.h"

#include "stm32core.h"
#include "rfm95w_drv.h"
#include "bmp5_drv.h"
#include "vl53l1x_drv.h"
#include "mmc5983ma_drv.h"
#include "spi_bus.h"

#include "stm_sim_io.h"
#include "sim_usb.h"

// Everything the RTOS threads reference must outlive stm_main(): main()'s stack
// is reclaimed once osKernelStart() runs (the port resets MSP), so these are static.

// highest-level platform runtime context, providing bindings for everything we need
static PlatformRuntime stm_runtime;

// context for STM state machine operation with RTOS
static StmStateMachine stm_sm;

// IO layer fed into the runtime

#ifdef HITL_SIM
    // TODO: update for sim
    static SphinxIO io = {
        .get_time_ms = xTaskGetTickCount,

        .baro_init = hitl_altimeter_init,
        .baro_read = hitl_altimeter_read, 
        
        .tof_init = hitl_altimeter_tof_init,
        .tof_read = hitl_altimeter_tof_read,

        .imu_init = hitl_imu_init,
        .imu_read = hitl_imu_read,

        .magn_init = hitl_magn_init,
        .magn_read = hitl_magn_read,

        .gps_init = hitl_gps_init,
        .gps_read = hitl_gps_read
    }; 
#else
    static SphinxIO io = {

        .get_time_ms = xTaskGetTickCount,

        .radio_init = RadioConfig,
        .radio_transmit = RadioTransmit,
        .radio_receive = RadioReceive,
        //tempearature sensor (channel 18) and VREFINT (channel 19), ADC3_IN18. 
        .health_check_temp = MCUGetTemp,

        .baro_init = bmp5_config,
        .baro_read = bmp5_read_altitude, 
        
        .tof_init = tof_config,
        .tof_read = tof_read_altitude
    }; 
#endif

// worker thread configs (thread_idx must match Algorithm.thread_idx)
static StmThreadConfig thread_radio_recv  = { .ctx = &stm_sm, .thread_idx = THREAD_RADIO_RECV,  .period_ms = 100 };
static StmThreadConfig thread_radio_send  = { .ctx = &stm_sm, .thread_idx = THREAD_RADIO_SEND,  .period_ms = RADIO_SEND_THREAD_PERIOD };
static StmThreadConfig thread_10hz  = { .ctx = &stm_sm, .thread_idx = THREAD_10HZ,  .period_ms = 100 };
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

STM_THREAD(sm_radio_send,  WORKER_STACK_BYTES, osPriorityAboveNormal1);
STM_THREAD(sm_radio_recv,  WORKER_STACK_BYTES, osPriorityAboveNormal1);

STM_THREAD(sm_w10hz,   WORKER_STACK_BYTES, osPriorityAboveNormal1);
STM_THREAD(sm_w20hz,   WORKER_STACK_BYTES, osPriorityAboveNormal1);
STM_THREAD(sm_w30hz,   WORKER_STACK_BYTES, osPriorityAboveNormal2);
STM_THREAD(sm_w50hz,   WORKER_STACK_BYTES, osPriorityAboveNormal3);
STM_THREAD(sm_w100hz,  WORKER_STACK_BYTES, osPriorityAboveNormal4);

#ifdef HITL_SIM
#define HITL_STACK_BYTES    (4 * 1024)
STM_THREAD(sm_hitl,    HITL_STACK_BYTES,   osPriorityAboveNormal);

// only ctx and period_ms are used by hitl_thread
static StmThreadConfig hitl_thread_conf = { .ctx = &stm_sm, .period_ms = 10 };
#endif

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
    osThreadNew(stm_state_machine_thread, &thread_radio_send,  &sm_radio_send_attr);
    osThreadNew(stm_state_machine_thread, &thread_radio_recv,  &sm_radio_recv_attr);


    osThreadNew(stm_state_machine_thread, &thread_10hz,  &sm_w10hz_attr);
    osThreadNew(stm_state_machine_thread, &thread_20hz,  &sm_w20hz_attr);
    osThreadNew(stm_state_machine_thread, &thread_30hz,  &sm_w30hz_attr);
    osThreadNew(stm_state_machine_thread, &thread_50hz,  &sm_w50hz_attr);
    osThreadNew(stm_state_machine_thread, &thread_100hz, &sm_w100hz_attr);

#ifdef HITL_SIM
    // sim link: exchanges sensor state / commands with the simulator over USB
    osThreadNew(hitl_thread, &hitl_thread_conf, &sm_hitl_attr);
#endif

    osThreadExit();
}

// Called from main() after osKernelInitialize() and before osKernelStart().
// Only RTOS object creation happens here; nothing that needs the tick.
void stm_main(void) {
    // SPI bus locks must exist before any thread that touches SPI runs
    spi_bus_init();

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

#ifdef HITL_SIM
void hitl_thread(void* argument) {
    StmThreadConfig* hitl_thread_conf = (StmThreadConfig*) argument;
    uint32_t hitl_period_ms = hitl_thread_conf->period_ms;

    TickType_t period = pdMS_TO_TICKS(hitl_period_ms);

    sim_usb_init();

    while (sim_usb_recv_state()){
        TickType_t last_wake = osKernelGetTickCount();
        
        State* cur = stm_state_machine_get_state(hitl_thread_conf->ctx);
        FcToSimPacket* cmd = sim_usb_command(); 
        cmd->state_id = (cur != NULL) ? cur->state_id : 0; 

        if (!sim_usb_send_command()) break; 

        osDelayUntil(last_wake + period);
    }

    osThreadExit(); 

}
#endif
