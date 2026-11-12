#ifndef __STATE_H__
#define __STATE_H__

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "algorithm.h"

#define MAX_ALGORITHMS 32

typedef enum {
    STATE_IDLE,
    STATE_IMU_CALIBRATION,
    STATE_MAG_CALIBRATION,
    STATE_TOF_CALIBRATION,
    STATE_BARO_CALIBRATION,
    STATE_TVC_POLARITY_CHECKOUT,
    STATE_TVC_SERVO_ONE_TEST,
    STATE_TVC_SERVO_TWO_TEST,
    STATE_PROPELLER_ONE_TEST,
    STATE_PROPELLER_TWO_TEST,
    STATE_NAV_TEST,
    STATE_STARTUP,
    STATE_ASCENT,
    STATE_HOVER,
    STATE_PRIMARY_DESCENT,
    STATE_TERMINAL_DESCENT,
    STATE_LANDING,
    STATE_SYSTEM_SAFING,
    STATE_ABORT,
    STATE_EMERGENCY_LANDING,
} FlightStates;

static bool state_is_calibration(FlightStates state) {
    return state == STATE_IMU_CALIBRATION ||
           state == STATE_MAG_CALIBRATION ||
           state == STATE_TOF_CALIBRATION ||
           state == STATE_BARO_CALIBRATION;
}

static bool state_is_checkpoint(FlightStates state) {
    return state == STATE_TVC_POLARITY_CHECKOUT ||
           state == STATE_TVC_SERVO_ONE_TEST ||
           state == STATE_TVC_SERVO_TWO_TEST ||
           state == STATE_PROPELLER_ONE_TEST ||
           state == STATE_PROPELLER_TWO_TEST ||
           state == STATE_NAV_TEST;
}

static bool state_is_flight(FlightStates state) {
    return state == STATE_STARTUP ||
           state == STATE_ASCENT ||
           state == STATE_HOVER ||
           state == STATE_PRIMARY_DESCENT ||
           state == STATE_TERMINAL_DESCENT ||
           state == STATE_LANDING ||
           state == STATE_SYSTEM_SAFING;
}

static bool state_is_bad(FlightStates state) {
    return state == STATE_ABORT || state == STATE_EMERGENCY_LANDING;
}

typedef struct {
    Algorithm *algorithms[MAX_ALGORITHMS];
    size_t algorithm_count;
    uint32_t alg_enabled;  // bitfield of algorithm enables (based on MAX_ALGORITHMS)
    uint16_t state_id; 
} State;

// state helpers
// TODO: note that these are currently not very safe to use and aren't incorporated into algorithm lifecycle (ie. disabling an Algorithm doesn't run its stop())
void state_alg_set_enabled(State* state, uint8_t idx, bool enabled);
bool state_alg_get_enabled(State* state, uint8_t idx);

// state lifecycle
void state_start(PlatformRuntime *runtime, State *state);
void state_loop(PlatformRuntime *runtime, ThreadIdx thread_idx, State *state);
void state_stop(PlatformRuntime *runtime, State *state);

// state helpers
bool state_equal(State* state, uint16_t id);

#endif