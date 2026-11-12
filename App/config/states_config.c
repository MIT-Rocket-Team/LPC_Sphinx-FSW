#include "states_config.h"
#include "sphinx_data.h"
#include "read_alt.h"
#include "read_imu.h"
#include "read_gps.h"
#include "read_magn.h"
#include "alg_radio_receive.h"
#include "alg_radio_send.h"
#include "alg_health_check.h"
#include "alg_generic_pid_update.h"
#include "config.h"
#include "ekf_update_gps.h"
#include "sphinx_data.h"
#include "ekf_update_accel.h"
#include "ekf_update_magn.h"
#include "ekf_update_alt.h"
#include "ekf_predict.h"

// algorithms (may need to move to separate file)
Algorithm alg_read_tof;
Algorithm alg_read_baro;
Algorithm alg_read_imu;
Algorithm alg_read_gps;
Algorithm alg_read_magn;
Algorithm alg_altim_read;
Algorithm alg_kalman_accel;
Algorithm alg_kalman_gps;
Algorithm alg_some_pid;
Algorithm alg_baro_pid;
Algorithm alg_tof_pid;

Algorithm alg_ekf_update_accel;
Algorithm alg_ekf_update_gps;
Algorithm alg_ekf_update_magn;
Algorithm alg_ekf_update_baro;
Algorithm alg_ekf_update_tof;
Algorithm alg_ekf_predict;

Algorithm alg_board_health_check;
Algorithm alg_radio_send;
Algorithm alg_radio_receive;

ImuCalibrate imu_biases;
MagnCalibrate magn_biases;
ImuReadParams imu_read_params;
MagnReadParams magn_read_params;

kalman_state ekf_state;
EkfPredictParams ekf_predict_params;
AltimeterReadings tof_read_params;
AltimeterReadings baro_read_params;
AltLpfState baro_lpf_state;
AltLpfState tof_lpf_state;
ImuLpfState imu_lpf_state;
GpsLpfState gps_lpf_state;
MagnLpfState magn_lpf_state;

State idle_state = {
    // ONLY READ ON IDLE STATE
    .algorithms = {
        &alg_read_tof,
        &alg_read_baro,
        &alg_altim_read,
        &alg_kalman_accel,
        &alg_kalman_gps,
        &alg_board_health_check,
    },
    .algorithm_count = 6,
    .alg_enabled = 0xFF,  
    .state_id = STATE_IDLE
};


State startup_state = {
    .algorithms = {
        // SENSOR READS FIRST
        &alg_read_baro,
        &alg_read_tof,
        &alg_read_imu,
        &alg_read_magn,
        &alg_read_gps,

        // PREDICT BEFORE UPDATE
        &alg_ekf_predict,

        // UPDATES
        &alg_ekf_update_accel,
        &alg_ekf_update_magn,
        &alg_ekf_update_gps,
        &alg_ekf_update_tof,
        &alg_ekf_update_baro, 

        // RADIO SENDS
        &alg_radio_send,
        &alg_radio_receive,

        // GENERAL HEALTH
        &alg_board_health_check
    },
    .algorithm_count = 14, 
    .alg_enabled = 0xFFF, 
    .state_id = STATE_STARTUP
};

State imu_calibration_state = {
    .state_id = STATE_IMU_CALIBRATION
};

State mag_calibration_state = {
    .state_id = STATE_MAG_CALIBRATION
};

State tof_calibration_state = {
    .state_id = STATE_TOF_CALIBRATION
};

State baro_calibration_state = {
    .state_id = STATE_BARO_CALIBRATION
};

State tvc_polarity_checkout_state = {
    .state_id = STATE_TVC_POLARITY_CHECKOUT
};

State tvc_servo_one_test_state = {
    .state_id = STATE_TVC_SERVO_ONE_TEST
};

State tvc_servo_two_test_state = {
    .state_id = STATE_TVC_SERVO_TWO_TEST
};

State propeller_one_test_state = {
    .state_id = STATE_PROPELLER_ONE_TEST
};

State propeller_two_test_state = {
    .state_id = STATE_PROPELLER_TWO_TEST
};

State nav_test_state = {
    .state_id = STATE_NAV_TEST
};

State ascent_state = {
    .state_id = STATE_ASCENT
};

State hover_state = {
    .state_id = STATE_HOVER
};

State primary_descent_state = {
    .state_id = STATE_PRIMARY_DESCENT
};

State terminal_descent_state = {
    .state_id = STATE_TERMINAL_DESCENT
};

State landing_state = {
    .state_id = STATE_LANDING
};

State system_safing_state = {
    .state_id = STATE_SYSTEM_SAFING
};

State abort_state = {
    .state_id = STATE_ABORT
};

State emergency_landing_state = {
    .state_id = STATE_EMERGENCY_LANDING
};

void state_setup(PlatformRuntime *runtime) {
    // init algorithms
    health_check_init(&alg_board_health_check);
    radio_send_init(&alg_radio_send);
    radio_receive_init(&alg_radio_receive);
    // init read algorithms
    baro_lpf_state = (AltLpfState){0};
    tof_lpf_state = (AltLpfState){0};
    imu_lpf_state = (ImuLpfState){0};
    gps_lpf_state = (GpsLpfState){0};
    magn_lpf_state = (MagnLpfState){0};
    imu_read_params = (ImuReadParams){
        .readings = sphinx_data.imu_readings,
        .biases = &imu_biases,
    };
    magn_read_params = (MagnReadParams){
        .readings = sphinx_data.magn_readings,
        .biases = &magn_biases,
    };
    alt_read_init(&alg_read_tof, sphinx_data.tof_readings,  &tof_lpf_config, &tof_lpf_state);
    alt_read_init(&alg_read_baro, sphinx_data.baro_readings,  &baro_lpf_config, &baro_lpf_state);
    imu_read_init(&alg_read_imu, &imu_read_params, &imu_lpf_config, &imu_lpf_state);
    gps_read_init(&alg_read_gps, sphinx_data.gps_readings, &gps_lpf_config, &gps_lpf_state);
    magn_read_init(&alg_read_magn, &magn_read_params, &magn_lpf_config, &magn_lpf_state);

    // Init Kalman filter
    init_kalman_state(&ekf_state, sphinx_data.state_est);

    // set parameters for ekf
    ekf_predict_params.imu_readings = sphinx_data.imu_readings;
    ekf_predict_params.controller_output = sphinx_data.controller_output;

    for (int i = 0; i < 9; i++) ekf_state.covariance[i * 9 + i] = kalman_initial_cov_diag[i];
    // init predict
    ekf_predict_init(&alg_ekf_predict,&ekf_state, &ekf_predict_config, &ekf_predict_params);

    // init pid
    // TODO: this is just a mockup of how this will look like
    generic_pid_update_init(&alg_some_pid, NULL, NULL); 

    // init update algs
    accel_update_init(&alg_ekf_update_accel, &ekf_state, &kalman_accel_config, sphinx_data.controller_output); // Note: PID needs to be implemented
    gps_update_init(&alg_ekf_update_gps, &ekf_state, &kalman_gps_config, sphinx_data.gps_readings);
    magn_update_init(&alg_ekf_update_magn, &ekf_state, &kalman_magn_config, sphinx_data.magn_readings);
    alt_update_init(&alg_ekf_update_baro,&ekf_state, &kalman_altim_config, sphinx_data.baro_readings);  
    alt_update_init(&alg_ekf_update_tof,&ekf_state, &kalman_altim_config, sphinx_data.tof_readings);  

    // more setup if we'd like (ie. global state)
}

bool state_transition_allowed(FlightStates current, FlightStates next) {
    switch (current) {
        case STATE_IDLE:
            return next == STATE_IMU_CALIBRATION ||
                   next == STATE_MAG_CALIBRATION ||
                   next == STATE_TOF_CALIBRATION ||
                   next == STATE_BARO_CALIBRATION ||
                   next == STATE_TVC_POLARITY_CHECKOUT ||
                   next == STATE_TVC_SERVO_ONE_TEST ||
                   next == STATE_TVC_SERVO_TWO_TEST ||
                   next == STATE_PROPELLER_ONE_TEST ||
                   next == STATE_PROPELLER_TWO_TEST ||
                   next == STATE_NAV_TEST ||
                   next == STATE_STARTUP;
        case STATE_IMU_CALIBRATION:
            return next == STATE_MAG_CALIBRATION || next == STATE_IDLE;
        case STATE_MAG_CALIBRATION:
            return next == STATE_TOF_CALIBRATION || next == STATE_IDLE;
        case STATE_TOF_CALIBRATION:
            return next == STATE_BARO_CALIBRATION || next == STATE_IDLE;
        case STATE_BARO_CALIBRATION:
            return next == STATE_STARTUP || next == STATE_IDLE;
        case STATE_TVC_POLARITY_CHECKOUT:
        case STATE_TVC_SERVO_ONE_TEST:
        case STATE_TVC_SERVO_TWO_TEST:
        case STATE_PROPELLER_ONE_TEST:
        case STATE_PROPELLER_TWO_TEST:
        case STATE_NAV_TEST:
            return next == STATE_IDLE || next == STATE_STARTUP;
        case STATE_STARTUP:
            return next == STATE_ASCENT || next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_ASCENT:
            return next == STATE_HOVER || next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_HOVER:
            return next == STATE_PRIMARY_DESCENT || next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_PRIMARY_DESCENT:
            return next == STATE_TERMINAL_DESCENT || next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_TERMINAL_DESCENT:
            return next == STATE_LANDING || next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_LANDING:
            return next == STATE_SYSTEM_SAFING || next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_SYSTEM_SAFING:
            return next == STATE_ABORT || next == STATE_EMERGENCY_LANDING;
        case STATE_ABORT:
            return false;
        case STATE_EMERGENCY_LANDING:
            return false;
        default:
            return false;
    }
}

State* state_check_for_transitions(PlatformRuntime *runtime, State *curState) {
    if (curState == NULL) {
        return &idle_state;
    }

    FlightStates current = (FlightStates)curState->state_id;
    State *next = NULL;

    switch (current) {
        case STATE_IDLE:
            // Set next when a valid command requests a state.
            break;

        case STATE_IMU_CALIBRATION:
            // Set next to mag_calibration_state when IMU calibration completes.
            break;

        // Add cases for the other states and their completion/flight conditions.

        default:
            break;
    }

    if (next == NULL) {
        return NULL;
    }

    if (!state_transition_allowed(current, (FlightStates)next->state_id)) {
        return NULL;
    }

    return next;
}