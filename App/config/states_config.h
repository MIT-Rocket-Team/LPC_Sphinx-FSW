#ifndef __STATES_H__
#define __STATES_H__

#include "state.h"

typedef enum FlightStates {
    STATE_IDLE, 
    STATE_FLIGHT
}; 

extern State idle_state; 
extern State flight_state; 

#endif