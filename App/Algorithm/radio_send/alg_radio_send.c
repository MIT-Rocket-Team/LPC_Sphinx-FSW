#include "alg_radio_send.h"
#include <platform_runtime.h>
#include <sphinx_data.h>
#include <sphinx_io.h>
#include <math.h>

void packetize_sensor_data(SphinxData *data, sensor_data_telemetry *packet){
    packet->altitude_bmp = data->raw_alti_readings->altitude_meters*10; // altitude_bmp = altitude (m) * 10
    packet->altitude_tof = data->raw_alti_readings->altitude_tof_meters; // altitude_tof = altitude (mm)

    packet->gyro_lsm[0] = data->imu_readings->gyro_mdps[3]/70;  // gyro_lsm = gyro (millideg/sec) / 70
    packet->gyro_lsm[1] = data->imu_readings->gyro_mdps[3]/70;  // gyro_lsm = gyro (millideg/sec) / 70
    packet->gyro_lsm[2] = data->imu_readings->gyro_mdps[3]/70;  // gyro_lsm = gyro (millideg/sec) / 70
    packet->accel_lsm[3] = data->imu_readings->accel_mg[3]/0.122;   // accel_lsm = accel (millig) / 0.122
    packet->mag_lis[3] = data->imu_readings->accel_mg[3]*2^10; //TO BE DONE // mag_lis = magnetometer (normalized: -1, 1) * 2^10
    packet->gyro_bno[3] = data->imu_readings->gyro_mdps[3]; //TO BE DONE  // gyro_bno = gyro (degrees)

    packet->lat_cd = data->gps_readings->north_m; // lat_cd = latitude (non-RTK)
    packet->lon_cd = data->gps_readings->east_m;  // lon_cd = longitude (non-RTK)

    packet->thrust = data->controller_output->thrust;
    packet->moment = data->controller_output->moment; 
    packet->beta_y_deg = data->controller_output->beta_y_rad * 180.0 / M_PI;
    packet->beta_z_deg = data->controller_output->beta_z_rad * 180.0 / M_PI;

    packet->props_top_pwm = data->controller_output->props_top_pwm; // pwm (1000-2500)
    packet->props_btm_pwm = data->controller_output->props_btm_pwm; // pwm (1000-2500)
    packet->tvc_y_deg = data->controller_output->tvc_y_deg;    //degrees
    packet->tvc_z_deg = data->controller_output->tvc_z_deg;    //degrees
    
    packet->core_temp = data->fc_health->power_board_core_temp; //Celcius

}

void radio_send_init(Algorithm* alg) {
    alg->start = radio_send_start; 
    alg->loop = radio_send_loop; 
    alg->stop = radio_send_stop;
    // no context, no params 
    alg->context = NULL; 
    alg->params = NULL; 
    alg->thread_idx = 1; 
}

void radio_send_start(Algorithm *self, PlatformRuntime *runtime) {}

void radio_send_loop(Algorithm *self, PlatformRuntime *runtime) {
    sensor_data_telemetry telemetry; // Initialize sensor_data_telemetry object
    // #ifdef FREERTOS_ENABLED
    //     // don't wait longer than the thread loop time
    //     // osMutexAcquire(sphinx_sensors.data_rw_lock, pdMS_TO_TICKS(10)); 
    // #endif
    // TODO: may need to separate if they have separate timings

    packetize_sensor_data(&sphinx_data, &telemetry); // compress data into readable form for telemetry

    runtime->io->radio_init(); // initialize radio
    runtime->io->radio_transmit(&telemetry);
    
    // #ifdef FREERTOS_ENABLED
    //     // osMutexRelease(sphinx_sensors.data_rw_lock); 
    // #endif
}

void radio_send_stop(Algorithm *self, PlatformRuntime *runtime) {}
