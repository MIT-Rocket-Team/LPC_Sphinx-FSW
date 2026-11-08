#include "alg_radio_receive.h"
#include <platform_runtime.h>
#include <sphinx_data.h>
#include <sphinx_io.h>
#include <math.h>   

bool flight_command_decode(uint8_t raw_command, FlightCommands *command) {
    if (command == NULL) {
        return false;
    }

    switch (raw_command) {
        case SET_IDLE:
        case CALIBRATE_IMU:
        case CALIBRATE_MAGN:
        case CALIBRATE_TOF:
        case CALIBRATE_BARO:
        case CHECKOUT_TVC_POLARITY:
        case TEST_TVC_SERVO_ONE:
        case TEST_TVC_SERVO_TWO:
        case TEST_PROPELLER_ONE:
        case TEST_PROPELLER_TWO:
        case TEST_NAV:
        case STARTUP:
        case ASCEND:
        case HOVER:
        case DO_PRIMARY_DESCENT:
        case DO_TERMINAL_DESCENT:
        case LAND:
        case DO_SYSTEM_SAFE:
        case ABORT:
        case DO_EMERGENCY_LANDING:
            *command = (FlightCommands)raw_command;
            return true;
        default:
            return false;
    }
}

void radio_receive_init(Algorithm* alg) {
    alg->start = radio_receive_start; 
    alg->loop = radio_receive_loop; 
    alg->stop = radio_receive_stop;
    // no context, no params 
    alg->context = NULL; 
    alg->params = NULL; 
    alg->thread_idx = 1; 
}

void radio_receive_start(Algorithm *self, PlatformRuntime *runtime) {}

void radio_receive_loop(Algorithm *self, PlatformRuntime *runtime) {
    sensor_data_telemetry telemetry = {0};

    runtime->io->radio_init(); // initialize radio
    
 // receive and validate packet and convert to flight command, reads flight command by check_for_transitions thing, maps to state then returns target   
}

void radio_receive_stop(Algorithm *self, PlatformRuntime *runtime) {}