#include "calibrate_imu.h"
#include "states_config.h"
#include "platform_runtime.h"
#include "sphinx_io.h"
#include "lpf.h"

static ImuCalibrateContext imu_calibrate_context = {.max_packets=1818};

void imu_calibrate_init(Algorithm* alg, ImuCalibrateParams* params, const ImuCalibrateConfig* config) {
    alg->start = imu_calibrate_start; 
    alg->loop = imu_calibrate_loop; 
    alg->stop = imu_calibrate_stop;

    alg->configs = config; 
    alg->params = params;
    alg->context = &imu_calibrate_context;

    alg->thread_idx = THREAD_30HZ;
}

void imu_calibrate_start(Algorithm *self, PlatformRuntime *runtime) {
    ImuCalibrateParams* params = (ImuCalibrateParams*) self->params;
    ImuCalibrate* biases = (ImuCalibrate*)params->biases; 
    ImuCalibrateContext* totals = (ImuCalibrateContext*) self->context;



    for (int i =0; i < 3; i++) {
        totals->accel_total[i] = 0;
        totals->gyro_total[i] = 0;

        biases->accel_bias[i] = 0;
        biases->gyro_bias[i] = 0;
    }
    biases->num_packets = 0;
}

void imu_calibrate_loop(Algorithm *self, PlatformRuntime *runtime) {
    ImuCalibrateParams* params = (ImuCalibrateParams*) self->params;
    ImuCalibrate* biases = (ImuCalibrate*) params->biases;   
    ImuReadings* imu_readings = (ImuReadings*) params->readings;
    ImuCalibrateContext* totals = (ImuCalibrateContext*) self->context;
    ImuCalibrateConfig* configs = (ImuCalibrateConfig*) self->configs;

    for (int i=0; i < 3; i++) {
        totals->accel_total[i] = totals->accel_total[i] + imu_readings->accel_mg[i];
        totals->gyro_total[i] = totals->gyro_total[i] + imu_readings->gyro_mdps[i];
    }

    biases->num_packets = biases->num_packets + 1;
    if (biases->num_packets > totals->max_packets) runtime->request_transition(runtime->state_machine_ctx, &idle_state);

}

void imu_calibrate_stop(Algorithm *self, PlatformRuntime *runtime) {
    ImuCalibrateParams* params = (ImuCalibrateParams*) self->params;
    ImuCalibrate* biases = (ImuCalibrate*)params->biases; 
    ImuCalibrateContext* totals = (ImuCalibrateContext*) self->context;
    ImuCalibrateConfig* configs = (ImuCalibrateConfig*) self->configs;
    double gravity = configs->gravity;
    
    for (int i = 0; i <3; i++){
        biases->accel_bias[i]= totals->accel_total[i]/biases->num_packets;
        biases->gyro_bias[i]= totals->gyro_total[i]/biases->num_packets;
    }
    
    biases->accel_bias[0] = biases->accel_bias[0]-gravity;
    biases->num_packets = 0;

}