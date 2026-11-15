#ifndef __SIM_PROTOCOL_H__
#define __SIM_PROTOCOL_H__

// ---------------------------------------------------------------------------
// Wire contract between the host build of the flight software and the rocket
// simulator. This header is shared by both softwares.
// Transport: UDP over loopback (or a LAN), strict lockstep request/response.
//   1. sim  -> fc   SimToFcPacket   (sensor truth for tick N)
//   2. fc   -> sim  FcToSimPacket   (actuator commands computed from tick N)
// ---------------------------------------------------------------------------

#include <stdint.h>
#include "sphinx_data.h"

// Default UDP port the flight software binds. Override with SIM_LINK_PORT env.
#define SIM_LINK_FC_PORT      5800

// SimToFcPacket.sensor_valid bits. The sim sets a bit when that reading is
// fresh this tick; the fc mirrors it into AltimeterReadings.*_available.
#define SIM_SENSOR_BARO       (1u << 0)
#define SIM_SENSOR_TOF        (1u << 1)

// SimToFcPacket.sim_flags bits
#define SIM_FLAG_SHUTDOWN     (1u << 0)   // last packet; fc should exit cleanly

// The sim sends SI units; the flight software's ImuReadings use the hardware
// IMU's units (milli-g, millideg/s). Readers convert with these on the fc side.
// 9.81 must match GRAVITY_ACCEL (kalman_utils.h), which converts mg back to m/s^2.
#define SIM_MPS2_TO_MG        (1000.0 / 9.81)
#define SIM_RADS_TO_MDPS      (180000.0 / 3.14159265358979323846)

// ---------------------------------------------------------------------------
// sim -> fc: everything the sensors would have measured at sim_time_s.
// Doubles first, then 4-byte fields
// ---------------------------------------------------------------------------
typedef struct {
    double   sim_time_s;        // sim clock at the start of this tick
    double   accelerometer[3];  // m/s^2, body frame
    double   gyroscope[3];      // rad/s, body frame
    double   magnetometer[3];   // magnetometer direction, body frame
    double   gps[2];             // gps position
    double   altitude_m;        // barometric altitude
    double   altitude_tof_m;    // time-of-flight altitude          

    uint32_t sim_flags;         // SIM_FLAG_* bits

    sphinx_uplink uplink; 
} __attribute__((packed)) SimToFcPacket;

// ---------------------------------------------------------------------------
// fc -> sim: what the flight software wants the vehicle to do for this tick.
// ---------------------------------------------------------------------------
typedef struct {
    uint32_t state_id;          // FlightStates value the fc is in

    // TODO: actuator commands (likely TVC gimbal angles) once the vehicle's actuators are defined
    uint16_t pwm_top;  // top speed
    uint16_t pwm_bot;  // bottom speed
    double b_y;    // y servo
    double b_z;    // z servo

    sensor_data_telemetry telemetry; 
} __attribute__((packed)) FcToSimPacket;

// Both programs must agree byte-for-byte. If these fire, a compiler is padding
// differently than expected and the structs need explicit padding members.

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(SimToFcPacket) == 118, "SimToFcPacket layout changed");
_Static_assert(sizeof(FcToSimPacket) == 268, "FcToSimPacket layout changed");
#endif
#endif
