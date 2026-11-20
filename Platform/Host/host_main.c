#include "host_main.h"
#include "platform_runtime.h"
#include "host_state_machine.h"
#include "states_config.h"
#include "sphinx_data.h"
#include "host_io.h"
#include "sim_link.h"
#include <stdio.h>

int main() {

    #ifdef WIN
        printf("Running sim on windows\r\n"); 
    #endif
    #ifdef UNIX
        printf("Running sim on unix\r\n");
    #endif 
    
    PlatformRuntime host_runtime = {0}; 

    // context for host state machine operation (without RTOS)
    HostStateMachine host_sm;
    host_sm.runtime = &host_runtime; 
    host_sm.cur_state = NULL;
    host_sm.next_state = NULL; 


    // some other methods we have to implement for IO
    SphinxIO io = {

        .get_time_ms = host_time_ms,

        .radio_init = NULL, 
        .radio_transmit = radio_transmit, 
        .radio_receive = radio_receive,

        .health_check_power_supply_voltage = NULL, 
        .health_check_servo_voltage = NULL, 
        .health_check_logic_voltage = NULL, 
        .health_check_overview = NULL,
        .health_check_temp = NULL, 

        .imu_init = imu_init,
        .imu_read = imu_read,

        .baro_init = altimeter_init, 
        .baro_read = altimeter_read, 
        
        .tof_init = altimeter_tof_init,
        .tof_read = altimeter_tof_read,

        .magn_init = magn_init,
        .magn_read = magn_read,

        .gps_init = gps_init,
        .gps_read = gps_read,

        .sd_init = NULL, 
        .sd_write = NULL,

        .tvc_y_write = tvc_y_write,
        .tvc_z_write = tvc_z_write,

        .pwm_top_write = pwm_top_write,
        .pwm_bottom_write = pwm_bottom_write
    };

    // calls all the init() methods in io
    sphinx_io_init(&io); 
    
    // init host runtime
    host_runtime.state_machine_ctx = &host_sm;
    host_runtime.io = &io;
    host_runtime.request_transition = (StateTransitionRequestFn)host_state_machine_request_transition; 
    host_runtime.get_state = (CurrentStateGetFn)host_state_machine_get_state; 
    host_runtime.enable_threads = true; // host_state_machine runs each thread group at its STM rate

    state_setup(&host_runtime); 

    host_state_machine_request_transition(&host_sm, &primary_descent); 


    #ifdef DISABLE_LINK
        while (true) {
            loop_host_state_machine(&host_sm); 
        }
    #else


        // the simulator drives our clock, so there is nothing to do until it connects
        if (!sim_link_init(0)) return 1; 


        // one iteration == one simulator tick: block for the sensors the sim sends,
        // run the state machine over them, then send back what we decided
        while (sim_link_recv_state()) {
            printf("Starting one simulation loop. \r\n"); 
            loop_host_state_machine(&host_sm); 

            VehicleState* e = sphinx_data.state_est;
            // fprintf(stderr, "EST,%.4f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f\n", sim_link_state()->sim_time_s,
            //         e->px, e->py, e->pz, e->vx, e->vy, e->vz, e->qw, e->qx, e->qy, e->qz);

            // fprintf(stderr, "SENDING,%.4f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f\n", sim_link_state()->sim_time_s,
            //         sim_link_command()->telemetry.px, sim_link_command()->telemetry.py, sim_link_command()->telemetry.pz, sim_link_command()->telemetry.vx, sim_link_command()->telemetry.vy, sim_link_command()->telemetry.vz, sim_link_command()->telemetry.qw, sim_link_command()->telemetry.qx, sim_link_command()->telemetry.qy, sim_link_command()->telemetry.qz);

            State* cur = host_state_machine_get_state(&host_sm); 
            if (cur != NULL) printf("Current State: %d\r\n", cur->state_id); 
            FcToSimPacket* cmd = sim_link_command(); 
            cmd->state_id = (cur != NULL) ? cur->state_id : 0; 

            sim_link_send_command(); 
            // if (!sim_link_send_command()) break; 
        }

        sim_link_shutdown(); 

    #endif
    return 0; 

}