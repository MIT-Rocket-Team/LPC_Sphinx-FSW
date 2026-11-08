#ifndef __STATES_CONFIG_H__
#define __STATES_CONFIG_H__

#include <state.h>

extern State idle_state;
extern State imu_calibration_state;
extern State mag_calibration_state;
extern State tof_calibration_state;
extern State baro_calibration_state;
extern State tvc_polarity_checkout_state;
extern State tvc_servo_one_test_state;
extern State tvc_servo_two_test_state;
extern State propeller_one_test_state;
extern State propeller_two_test_state;
extern State nav_test_state;
extern State startup_state;
extern State ascent_state;
extern State hover_state;
extern State primary_descent_state;
extern State terminal_descent_state;
extern State landing_state;
extern State system_safing_state;
extern State abort_state;
extern State emergency_landing_state;

void state_setup(PlatformRuntime *runtime); 
State* state_check_for_transitions(PlatformRuntime *runtime, State *curState); 
bool state_transition_allowed(FlightStates current, FlightStates next);


#endif