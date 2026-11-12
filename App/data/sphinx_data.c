#include "sphinx_data.h"

FC_Health fc_health = {0};
AltimeterReadings baro_readings = {0}; 
AltimeterReadings tof_readings = {0};

// identity quaternion (qw = 1) so attitude math is valid before the first update
// TODO: UPDATE VALUES
VehicleState state_est = { .qw = 1.0 }; // note: initalized to 1 bc if 0 then will never update
VehicleState state_ref = { .qw = 1.0 };

control_output controller_output = {0};

// sensor readings
ImuReadings imu_readings = {0};
GpsReadings gps_readings = {0};
MagnReadings magn_readings = {0};
AltimeterReadings baro_readings = {0}; 
AltimeterReadings tof_readings = {0};


SphinxData sphinx_data = {
    .baro_readings = &baro_readings,
    .tof_readings = &tof_readings,
    .state_est = &state_est,
    .state_ref = &state_ref,
    .imu_readings = &imu_readings,
    .controller_output = &controller_output,
    .gps_readings = &gps_readings,
    .fc_health = &fc_health,
    .magn_readings = &magn_readings
}; 
