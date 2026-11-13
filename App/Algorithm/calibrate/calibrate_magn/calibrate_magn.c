#include "calibrate_magn.h"
#include "states_config.h"
#include "platform_runtime.h"
#include "sphinx_io.h"
#include "lpf.h"

static MagnCalibrateContext magn_calibrate_context = {.magn_min={0, 0, 0}, .magn_max={0, 0, 0}, .max_packets=1818, .num_packets=0};

void magn_calibrate_init(Algorithm* alg, MagnCalibrateParams* params) {
    alg->start = magn_calibrate_start; 
    alg->loop = magn_calibrate_loop; 
    alg->stop = magn_calibrate_stop;

    alg->params = params;
    alg->context = &magn_calibrate_context;

    alg->thread_idx = THREAD_30HZ; // TODO: thread idx may be changed (depends on this sensor's data rate)
}

void magn_calibrate_start(Algorithm *self, PlatformRuntime *runtime) {
    MagnCalibrateParams* params = (MagnCalibrateParams*) self->params;
    MagnCalibrate* biases = (MagnCalibrate*)params->biases; 

    for (int i =0; i < 3; i++) {
        biases->magn_bias[i] = 0;
        biases->magn_scale[i] = 0;
    }
    biases->num_packets = 0; 
}

void magn_calibrate_loop(Algorithm *self, PlatformRuntime *runtime) {
    MagnCalibrateParams* params = (MagnCalibrateParams*) self->params;
    MagnCalibrate* biases = (MagnCalibrate*) params->biases;   
    MagnReadings* magn_readings = (MagnReadings*) params->readings;
    MagnCalibrateContext* context = (MagnCalibrateContext*) self->context;

    for (int i = 0; i <3; i++) {
        if(magn_readings->magn_mg[i] > context->magn_max[i]){
            context->magn_max[i] = magn_readings->magn_mg[i];
        }
        else if(magn_readings->magn_mg[i] < context->magn_min[i]){
            context->magn_min[i] = magn_readings->magn_mg[i];
        }
    }

    if (biases->num_packets > context->max_packets) runtime->request_transition(runtime->state_machine_ctx, &idle_state);

    biases->num_packets++;

}

void magn_calibrate_stop(Algorithm *self, PlatformRuntime *runtime) {
    MagnCalibrateParams* params = (MagnCalibrateParams*) self->params;
    MagnCalibrate* biases = (MagnCalibrate*)params->biases; 
    MagnCalibrateContext* context = (MagnCalibrateContext*) self->context;
    
    for (int i = 0; i <3; i++){
        biases->magn_bias[i] = (context->magn_max[i] + context->magn_min[i])/2;
        biases->magn_scale[i] = (context->magn_max[i] - context->magn_min[i])/2;
    }

}