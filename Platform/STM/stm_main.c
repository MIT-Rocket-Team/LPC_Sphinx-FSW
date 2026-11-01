#include "stm_main.h"
#include "platform_runtime.h"
#include "stm_state_machine.h"
#include "states_config.h"

#include "bmp5_drv.h"
#include "vl53l1x_drv.h"

#ifdef HITL_SIM
#include "stm_sim_io.h"
#include "sim_usb.h"
#include "FreeRTOS.h"
#endif

void stm_main(void) {
    // highest-level platform runtime context, providing bindings for everything we need
    PlatformRuntime stm_runtime = {0}; 

    // context for STM state machine operation with RTOS
    StmStateMachine stm_sm;
    stm_state_machine_init(&stm_sm);
    stm_sm.runtime = &stm_runtime; 

    
    // configure IO layer to be fed into runtime
    #ifdef HITL_SIM
        // TODO: update for sim
        SphinxIO io = {
            .altimeter_init = hitl_altimeter_init,
            .altimeter_read = hitl_altimeter_read, 
            
            .altimeter_tof_init = hitl_altimeter_tof_init,
            .altimeter_tof_read = hitl_altimeter_tof_read,

            .imu_init = hitl_imu_init,
            .imu_read = hitl_imu_read,

            .magn_init = hitl_magn_init,
            .magn_read = hitl_magn_read,

            .gps_init = hitl_gps_init,
            .gps_read = hitl_gps_read
        }; 
    #else
        SphinxIO io = {
            .altimeter_init = bmp5_config,
            .altimeter_read = bmp5_read_altitude, 
            
            .altimeter_tof_init = tof_config,
            .altimeter_tof_read = tof_read_altitude
        }; 
    #endif
    sphinx_io_init(&io); 

    // configure runtime with state machine context
    stm_runtime.state_machine_ctx = &stm_sm;
    stm_runtime.io = &io; 
    stm_runtime.request_transition = (StateTransitionRequestFn)stm_state_machine_request_transition;
    stm_runtime.get_state = (CurrentStateGetFn)stm_state_machine_get_state; 
    stm_runtime.enable_threads = true; 

    state_setup(&stm_runtime); 


    StmThreadConfig thread_20hz = {0};
    StmThreadConfig thread_30hz = {0};
    StmThreadConfig thread_100hz = {0};

    thread_20hz.ctx = &stm_sm;
    thread_20hz.thread_idx = 0;
    thread_20hz.period_ms = 50;

    thread_30hz.ctx = &stm_sm;
    thread_30hz.thread_idx = 1;
    thread_30hz.period_ms = 33;

    thread_100hz.ctx = &stm_sm;
    thread_100hz.thread_idx = 2;
    thread_100hz.period_ms = 10;

    stm_state_machine_request_transition(&stm_sm, &idle_state); 

    // create threads
    // master
    osThreadNew(stm_state_machine_master_thread, &stm_sm, NULL);

    // workers
    osThreadNew(stm_state_machine_thread, &thread_20hz, NULL);
    osThreadNew(stm_state_machine_thread, &thread_30hz, NULL);
    osThreadNew(stm_state_machine_thread, &thread_100hz, NULL);

    #ifdef HITL_SIM
    
    StmThreadConfig hitl_thread_conf;
    hitl_thread_conf.ctx = &stm_sm;
    hitl_thread_conf.thread_idx = 3;
    hitl_thread_conf.period_ms = 10;

    osThreadNew(hitl_thread, &hitl_thread_conf, NULL);
    #endif
    // yield control to rtos scheduler
}

#ifdef HITL_SIM

void hitl_thread(void* argument){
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

}
#endif