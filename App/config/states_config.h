#ifndef __STATES_H__
#define __STATES_H__

#include "state.h"
#include "read_alt.h"
#include "read_imu.h"
#include "read_gps.h"
#include "read_magn.h"
#include "alg_generic_pid_update.h"
#include "config.h"
#include "ekf_update_gps.h"
#include "sphinx_data.h"
#include "ekf_update_accel.h"
#include "ekf_update_magn.h"
#include "ekf_update_alt.h"
#include "ekf_predict.h"
#include "tvc_moment_to_beta.h"
#include "prop_steering.h"
#include "tvc_steering.h"
#include "thrust_scaling.h"

typedef enum FlightStates {
    // PREFLIGHT STATES
    STATE_IDLE, 
    STATE_IMU_CALIBRATION,
    STATE_MAGN_CALIBRATION,
    STATE_BARO_CALIBRATION,
    STATE_TOF_CALIBRATION,
    STATE_STARTUP,
    // OFF NOMINAL STATES
    STATE_ABORT,
    STATE_EMERGENCY_LANDING,
    // FLIGHT STATES
    STATE_ASCENT,
    STATE_HOVER,
    STATE_PRIMARY_DESCENT,
    STATE_TERMINAL_DESCENT,
    STATE_LANDING,
    STATE_SYSTEM_SAFE,
    // CHECKOUT STATES
    STATE_TVC_POLARITY_CHECKOUT,
    STATE_PROPELLER_ONE_TEST,
    STATE_PROPELLER_TWO_TEST,
    STATE_NAV_TEST,
}; 

// PREFLIGHT STATES
extern State idle_state; 
extern State flight_state; 
extern State magn_calibration_state;
extern State imu_calibration_state;
extern State baro_calibration_state;
extern State tof_calibration_state;

// OFF NOMINAL STATES
extern State abort_state;
extern State emergency_landing_state;

extern State startup_state;


#endif