#include "host_io.h"
#include <sim_link.h>
#include <stdio.h>
#include "time.h"


uint32_t host_time_ms() {
    return (uint32_t)((clock() * 1000) / CLOCKS_PER_SEC);
}

int8_t altimeter_init() {
    printf("altimeter init\r\n"); 
    return 0; 

}
int8_t altimeter_read(AltimeterReadings* readings) {
    // on the host a sensor read is a copy out of the snapshot the sim sent
    // at the top of this tick; sim_link owns the socket, this never blocks
    const SimToFcPacket* sim = sim_link_state();
    readings->altitude_meters = sim->altitude_m;
    return 0;

} 

int8_t altimeter_tof_init() {
    printf("tof init\r\n"); 
    return 0; 

}
int8_t altimeter_tof_read(AltimeterReadings* readings) {
    const SimToFcPacket* sim = sim_link_state();
    if (sim->altitude_tof_m < 0) return -1;    // sim has no new tof this tick
    readings->altitude_meters = sim->altitude_tof_m;
    return 0;

}

// TODO: update all these to get values from sim
int8_t imu_init() {
    printf("imu init\r\n"); 
    return 0;
}

int8_t imu_read(ImuReadings* readings) {
    const SimToFcPacket* sim = sim_link_state();
    // sim sends m/s^2 and rad/s; ImuReadings are milli-g and millideg/s
    readings->accel_mg[0] = sim->accelerometer[0] * SIM_MPS2_TO_MG;
    readings->accel_mg[1] = sim->accelerometer[1] * SIM_MPS2_TO_MG;
    readings->accel_mg[2] = sim->accelerometer[2] * SIM_MPS2_TO_MG;
    readings->gyro_mdps[0] = sim->gyroscope[0] * SIM_RADS_TO_MDPS;
    readings->gyro_mdps[1] = sim->gyroscope[1] * SIM_RADS_TO_MDPS;
    readings->gyro_mdps[2] = sim->gyroscope[2] * SIM_RADS_TO_MDPS;
    return 0;
}

int8_t magn_init() {
    printf("magn init\r\n"); 
    return 0;
}

int8_t magn_read(MagnReadings* readings) {
    const SimToFcPacket* sim = sim_link_state();
    readings->magn_mg[0] = sim->magnetometer[0];
    readings->magn_mg[1] = sim->magnetometer[1];
    readings->magn_mg[2] = sim->magnetometer[2];
    return 0;
}

int8_t gps_init() {
    printf("gps init\r\n"); 
    return 0;
}

int8_t gps_read(GpsReadings* readings) {
    const SimToFcPacket* sim = sim_link_state();
    readings->north_m = sim->gps[0];
    readings->east_m = sim->gps[1];
    return 0;
}
