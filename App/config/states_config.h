#ifndef __STATES_H__
#define __STATES_H__

#include "state.h"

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
    STATE_FLIGHT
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