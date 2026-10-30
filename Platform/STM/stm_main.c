#include "stm_main.h"
#include <platform_runtime.h>
#include <stm_state_machine.h>
#include <states_config.h>

#include <bmp5_drv.h>
#include <vl53l1x_drv.h>
#include <stm32core.h>
#include <rfm95w_drv.h>

void stm_main(void) {
    // highest-level platform runtime context, providing bindings for everything we need
    PlatformRuntime stm_runtime = {0}; 

    // context for STM state machine operation with RTOS
    StmStateMachine stm_sm;
    stm_state_machine_init(&stm_sm);
    stm_sm.runtime = &stm_runtime; 

    
    // configure IO layer to be fed into runtime
    #ifdef HIL_SIM
        // TODO: update for sim
        SphinxIO io = {}; 
    #else
        SphinxIO io = {
            .radio_init = RadioConfig
            .radio_transmit = RadioTransmit,
            .radio_receive = RadioReceive,
            //tempearature sensor (channel 18) and VREFINT (channel 19), ADC3_IN18. 
            .health_check_temp = MCUGetTemp,
            uint32_t raw;

/* if (HAL_ADC_Start(&hadc3) == HAL_OK &&
    HAL_ADC_PollForConversion(&hadc3, 10) == HAL_OK) {
    raw = HAL_ADC_GetValue(&hadc3);
    HAL_ADC_Stop(&hadc3);

    int32_t temp_c = __LL_ADC_CALC_TEMPERATURE(
        3300U, raw, LL_ADC_RESOLUTION_16B);
} */
//TODO: Checkout main.c and stm32 documentation to see where to implement

            //TODO: figure out where to actually get this data
            .health_check_power_supply_voltage = MCUGetPowerSupplyVoltage, 
            .health_check_servo_voltage = MCUGetServoVoltage,
            .health_check_logic_voltage = MCUGetLogicVoltage,
            .health_check_overview = MCUGetOverview,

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

    // yield control to rtos scheduler
}