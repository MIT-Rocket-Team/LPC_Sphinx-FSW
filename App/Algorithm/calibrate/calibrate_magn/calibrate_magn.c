#include "calibrate_magn.h"
#include "platform_runtime.h"
#include "sphinx_io.h"
#include "lpf.h"

void magn_calibrate_init(Algorithm* alg, MagnCalibrateParams* params, MagnCalibrateContext* context) {
    alg->start = magn_calibrate_start; 
    alg->loop = magn_calibrate_loop; 
    alg->stop = magn_calibrate_stop;

    alg->params = params;
    alg->context = context;

    alg->thread_idx = 1;
}

void magn_calibrate_start(Algorithm *self, PlatformRuntime *runtime) {
    MagnCalibrateParams* params = (MagnCalibrateParams*) self->params;
    MagnCalibrate* biases = (MagnCalibrate*)params->biases; 

    for (int i =0; i < 3; i++) {
        biases->magn_bias[i] = 0;
        biases->magn_scale[i] = 0;
    }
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