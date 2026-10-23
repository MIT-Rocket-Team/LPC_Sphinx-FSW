#include "host_io.h"
#include "sim_link.h"
#include <stdio.h>


int8_t mcu_temp_read(FC_Health* temp) {
    printf("mcu temp reading...\r\n"); 
    return 0; 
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
    readings->altitude_available = (sim->sensor_valid & SIM_SENSOR_BARO) != 0;
    return 0; 

} 

int8_t altimeter_tof_init() {
    printf("tof init\r\n"); 
    return 0; 

}
int8_t altimeter_tof_read(AltimeterReadings* readings) {
    const SimToFcPacket* sim = sim_link_state();
    readings->altitude_tof_meters = sim->altitude_tof_m;
    readings->altitude_tof_available = (sim->sensor_valid & SIM_SENSOR_TOF) != 0;
    return 0; 

}