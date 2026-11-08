#include "alg_radio_receive.h"
#include <platform_runtime.h>
#include <sphinx_data.h>
#include <sphinx_io.h>
#include <states_config.h>
#include <math.h>   

static State *flight_command_state(FlightCommands command) {
    switch (command) {
        case SET_IDLE: return &idle_state;
        case CALIBRATE_IMU: return &imu_calibration_state;
        case CALIBRATE_MAGN: return &mag_calibration_state;
        case CALIBRATE_TOF: return &tof_calibration_state;
        case CALIBRATE_BARO: return &baro_calibration_state;
        case CHECKOUT_TVC_POLARITY: return &tvc_polarity_checkout_state;
        case TEST_TVC_SERVO_ONE: return &tvc_servo_one_test_state;
        case TEST_TVC_SERVO_TWO: return &tvc_servo_two_test_state;
        case TEST_PROPELLER_ONE: return &propeller_one_test_state;
        case TEST_PROPELLER_TWO: return &propeller_two_test_state;
        case TEST_NAV: return &nav_test_state;
        case STARTUP: return &startup_state;
        case ASCEND: return &ascent_state;
        case HOVER: return &hover_state;
        case DO_PRIMARY_DESCENT: return &primary_descent_state;
        case DO_TERMINAL_DESCENT: return &terminal_descent_state;
        case LAND: return &landing_state;
        case DO_SYSTEM_SAFE: return &system_safing_state;
        case ABORT: return &abort_state;
        case DO_EMERGENCY_LANDING: return &emergency_landing_state;
        default: return NULL;
    }
}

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
    if (runtime == NULL || runtime->io == NULL ||
        runtime->io->radio_receive == NULL ||
        runtime->get_state == NULL || runtime->request_transition == NULL) {
        return;
    }

    uint8_t *raw_command;
    size_t received_length = 0;
    RadioRxStatus status = runtime->io->radio_receive(
        &raw_command, sizeof(raw_command), &received_length);
    if (status != RADIO_RX_OK || received_length != sizeof(raw_command)) {
        return;
    }

    FlightCommands command;
    if (!flight_command_decode(raw_command, &command)) {
        return;
    }

    State *current_state = runtime->get_state(runtime->state_machine_ctx);
    State *next_state = flight_command_state(command);
    if (current_state != NULL && next_state != NULL &&
        state_transition_allowed((FlightStates)current_state->state_id,
                                 (FlightStates)next_state->state_id)) {
        runtime->request_transition(runtime->state_machine_ctx, next_state);
    }
}

void radio_receive_stop(Algorithm *self, PlatformRuntime *runtime) {}