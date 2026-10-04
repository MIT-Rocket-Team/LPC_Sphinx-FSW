void packetize_sensor_data(SphinxData *Data, sensor_data_telemetry *packet){
    packet->altitude_bmp = data->raw_alti_reading->altimeter_meters*10;
    packet->altitude_tof = data->raw_alti_reading->altitude_tof_meters;
    packet->gyro_lsm[3] = data->imu_readings->gyro_mdps[3]/70;
    packet->accel_lsm[3] = data->imu_readings->accel_mg[3]/0.122;
    //packet->mag_lis[3] = data->imu_readings->accel_fresh*2^10; TO BE DONE
    //packet->gyro_bno[3] = data->imu_readings->gyro_fresh; TO BE DONE

    packet->lat_cd = data->
}