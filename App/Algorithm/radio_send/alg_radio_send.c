#include "alg_radio_send.h"
#include <platform_runtime.h>
#include <sphinx_data.h>
#include <sphinx_io.h>
#include <math.h>

void packetize_sensor_data(SphinxData *data, sensor_data_telemetry *packet){
    packet->altitude_bmp = data->baro_readings->altitude_meters * 10; // altitude_bmp = altitude (m) * 10
    packet->altitude_tof = data->tof_readings->altitude_meters * 1000; // altitude_tof = altitude (mm)
    packet->target_achieved_flag = data->target_achieved_flag;
    packet->landing_successful_flag = data->landing_successful_flag;

    for (int axis = 0; axis < 3; axis++) {
        packet->gyro_lsm[axis] = data->imu_readings->gyro_mdps[axis] / 70;
        packet->accel_lsm[axis] = data->imu_readings->accel_mg[axis] / 0.122;
    }
    if (data->state_est != NULL) {
        VehicleState *s = data->state_est; // EKF estimate
        packet->px = s->px;
        packet->py = s->py;
        packet->pz = s->pz;
        packet->vx = s->vx;
        packet->vy = s->vy;
        packet->vz = s->vz;
        packet->qw = s->qw;
        packet->qx = s->qx;
        packet->qy = s->qy;
        packet->qz = s->qz;
    }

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
    alg->thread_idx = THREAD_RADIO_SEND; 
}

void radio_send_start(Algorithm *self, PlatformRuntime *runtime) {}

void radio_send_loop(Algorithm *self, PlatformRuntime *runtime) {
    if (runtime == NULL || runtime->io == NULL || runtime->io->radio_transmit == NULL) {
        return; 
    }

    sensor_data_telemetry telemetry = {0};
    // #ifdef FREERTOS_ENABLED
    //     // don't wait longer than the thread loop time
    //     // osMutexAcquire(sphinx_sensors.data_rw_lock, pdMS_TO_TICKS(10)); 
    // #endif
    // TODO: may need to separate if they have separate timings

    packetize_sensor_data(&sphinx_data, &telemetry); // compress data into readable form for telemetry

    State *cur_state = runtime->get_state(runtime->state_machine_ctx);
    if (cur_state != NULL) {
        telemetry.state = cur_state->state_id;
    }
    
    runtime->io->radio_transmit(&telemetry);
    
    // #ifdef FREERTOS_ENABLED
    //     // osMutexRelease(sphinx_sensors.data_rw_lock); 
    // #endif
}

void radio_send_stop(Algorithm *self, PlatformRuntime *runtime) {}
