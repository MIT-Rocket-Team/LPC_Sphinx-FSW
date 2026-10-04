void packetize_sensor_data(SphinxData *Data, sensor_data_telemetry *packet){
    packet->altitude_bmp = data->raw_alti_reading->altimeter_meters*10; // altitude_bmp = altitude (m) * 10
    packet->altitude_tof = data->raw_alti_reading->altitude_tof_meters; // altitude_tof = altitude (mm)
    packet->gyro_lsm[3] = data->imu_readings->gyro_mdps[3]/70;  // gyro_lsm = gyro (millideg/sec) / 70
    packet->accel_lsm[3] = data->imu_readings->accel_mg[3]/0.122;   // accel_lsm = accel (millig) / 0.122
    //packet->mag_lis[3] = data->imu_readings->accel_fresh*2^10; TO BE DONE // mag_lis = magnetometer (normalized: -1, 1) * 2^10
    //packet->gyro_bno[3] = data->imu_readings->gyro_fresh; TO BE DONE  // gyro_bno = gyro (degrees)

    //packet->lat_cd = data->   // lat_cd = latitude (non-RTK)
    //packet->lon_cd = data->   // lon_cd = longitude (non-RTK)

    //packet->bmp_lpf = data-> // meters
    //packet->gyro_lpf[3] = data-> // deg / s
    //packet->attitude_lpf[4] = data->  // quaternion

    //packet->thrust = data-> 
    //packet->moment = data-> 
    //packet->beta_y_deg = data->
    //packet->beta_z_deg = data->

    //packet->props_top_pwm = data->    // pwm (1000-2500)
    //packet->props_btm_pwm = data->    // pwm (1000-2500)
    //packet->tvc_y_deg = data->    //degrees
    //packet->tvc_z_deg = data->    //degrees

    //packet->temp = data->    // temp = power board core temp (C) * 255 / 64

}