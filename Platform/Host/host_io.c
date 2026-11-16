#include "host_io.h"
#include <sim_link.h>
#include <stdio.h>
#include <math.h>
#include "time.h"
#include "config.h"
#include "interpolate.h"
#include "prop_steering.h"

uint32_t host_time_ms() {
#ifdef DISABLE_LINK
    return (uint32_t)((clock() * 1000) / CLOCKS_PER_SEC);
#else
    // the sim drives the clock: thread scheduling and state timers run on sim time
    return (uint32_t)(sim_link_state()->sim_time_s * 1000.0 + 0.5);
#endif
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
    readings->fix_quality = 1;
    readings->num_sats = 10;
    return 0;
}

// tvc_moment_to_beta maps degrees -> servo command through the Y/Z calibration
// tables; the sim wants the gimbal angle, so run the same tables backwards
int8_t tvc_y_write(uint16_t servo_cmd) {
    double deg = interpolate((double)servo_cmd, Y_servo, Y_angle);
    sim_link_command()->b_y = deg;
    return 0;
}

int8_t tvc_z_write(uint16_t servo_cmd) {
    double deg = interpolate((double)servo_cmd, Z_servo, Z_angle);
    sim_link_command()->b_z = deg;
    return 0;
}

int8_t pwm_top_write(uint16_t pwm_us) {
    sim_link_command()->pwm_top = pwm_us;
}

int8_t pwm_bottom_write(uint16_t pwm_us) {
    sim_link_command()->pwm_bot = pwm_us;
}

int8_t radio_transmit(sensor_data_telemetry* packaged_data) {
    memcpy(&sim_link_command()->telemetry, packaged_data, sizeof(*packaged_data));
    return 0; 
}

RadioRxStatus radio_receive(sphinx_uplink *uplink_buf) {
    memcpy(uplink_buf, &sim_link_state()->uplink, sizeof(*uplink_buf));
    return 0; 
}