#include "host_io.h"
#include "sim_link.h"
#include <stdio.h>


int8_t altimeter_init() {
    printf("altimeter init\r\n"); 
    return 0; 

}
int8_t altimeter_read(AltimeterReadings* readings) {
    // on the host a sensor read is a copy out of the snapshot the sim sent
    // at the top of this tick; sim_link owns the socket, this never blocks
    const SimToFcPacket* sim = sim_link_state();
    if ((sim->sensor_valid & SIM_SENSOR_BARO) == 0) return -1;   // sim has no new baro this tick
    readings->altitude_meters = sim->altitude_m;
    return 0;

} 

int8_t altimeter_tof_init() {
    printf("tof init\r\n"); 
    return 0; 

}
int8_t altimeter_tof_read(AltimeterReadings* readings) {
    const SimToFcPacket* sim = sim_link_state();
    if ((sim->sensor_valid & SIM_SENSOR_TOF) == 0) return -1;    // sim has no new tof this tick
    readings->altitude_meters = sim->altitude_tof_m;
    return 0;

}

// TODO: update all these to get values from sim
int8_t imu_init() {
    printf("imu init\r\n"); 
    return 0;
}

int8_t imu_read(ImuReadings* readings) {
    (void)readings;
    return -1;
}

int8_t magn_init() {
    printf("magn init\r\n"); 
    return 0;
}

int8_t magn_read(MagnReadings* readings) {
    (void)readings;
    return -1;
}

int8_t gps_init() {
    printf("gps init\r\n"); 
    return 0;
}

int8_t gps_read(GpsReadings* readings) {
    (void)readings;
    return -1;
}
