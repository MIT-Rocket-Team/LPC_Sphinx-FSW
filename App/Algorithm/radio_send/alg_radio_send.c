#include "alg_radio_send.h"

void packetize_sensor_data(SphinxData *data, sensor_data_telemetry *packet){
    packet->altitude_bmp = data->raw_alti_reading->altimeter_meters*10; // altitude_bmp = altitude (m) * 10
    packet->altitude_tof = data->raw_alti_reading->altitude_tof_meters; // altitude_tof = altitude (mm)

    packet->gyro_lsm[0] = data->imu_readings->gyro_mdps[3]/70;  // gyro_lsm = gyro (millideg/sec) / 70
    packet->gyro_lsm[1] = data->imu_readings->gyro_mdps[3]/70;  // gyro_lsm = gyro (millideg/sec) / 70
    packet->gyro_lsm[2] = data->imu_readings->gyro_mdps[3]/70;  // gyro_lsm = gyro (millideg/sec) / 70
    packet->accel_lsm[3] = data->imu_readings->accel_mg[3]/0.122;   // accel_lsm = accel (millig) / 0.122
    packet->mag_lis[3] = data->imu_readings->accel_fresh*2^10; //TO BE DONE // mag_lis = magnetometer (normalized: -1, 1) * 2^10
    packet->gyro_bno[3] = data->imu_readings->gyro_fresh; //TO BE DONE  // gyro_bno = gyro (degrees)

    packet->lat_cd = data->   // lat_cd = latitude (non-RTK)
    packet->lon_cd = data->   // lon_cd = longitude (non-RTK)

    packet->thrust = data->controller_output->thrust;
    packet->moment = data->controller_output->moment; 
    packet->beta_y_deg = data->controller_output->beta_y_deg;
    packet->beta_z_deg = data->controller_output->beta_z_deg;

    packet->props_top_pwm = data->controller_output->props_top_pwm; // pwm (1000-2500)
    packet->props_btm_pwm = data->controller_output->props_btm_pwm; // pwm (1000-2500)
    packet->tvc_y_deg = data->controller_output->tvc_y_deg;    //degrees
    packet->tvc_z_deg = data->controller_output->tvc_z_deg;    //degrees
    
    packet->temp = data->mp;   // temp = power board core temp (C) * 255 / 64 TODO: Get from main board, ask jieruei
    
}