#include "calibrate_alt.h"

void alt_calibrate_init(Algorithm* alg, AltCalibrateParams* params, AltCalibrateContext* context) {
    alg->start = alt_calibrate_start; 
    alg->loop = alt_calibrate_loop; 
    alg->stop = alt_calibrate_stop;

    alg->params = params;
    alg->context = context;

    alg->thread_idx = THREAD_30HZ; // TODO: thread idx may be changed (depends on this sensor's data rate)
}

void alt_calibrate_start(Algorithm *self, PlatformRuntime *runtime) {
    AltCalibrateParams* params = (AltCalibrateParams*) self->params;
    AltCalibrate* biases = (AltCalibrate*)params->biases; 

    biases->alt_bias = 0;
    biases->num_packets = 0; 

}

void alt_calibrate_loop(Algorithm *self, PlatformRuntime *runtime) {
    AltCalibrateParams* params = (AltCalibrateParams*) self->params;
    AltCalibrate* biases = (AltCalibrate*) params->biases;   
    AltimeterReadings* alt_readings = (AltimeterReadings*) params->readings;
    AltCalibrateContext* context = (AltCalibrateContext*) self->context;

    if (alt_readings->altitude_meters > context->alt_max) {
        context->alt_max = alt_readings->altitude_meters;
    }
    if (alt_readings->altitude_meters < context->alt_min) {
        context->alt_min = alt_readings->altitude_meters;
    }
    
    if (biases->num_packets > context->max_packets) runtime->request_transition(runtime->state_machine_ctx, &idle_state);

    biases->num_packets++;

}

void alt_calibrate_stop(Algorithm *self, PlatformRuntime *runtime) {
    AltCalibrateParams* params = (AltCalibrateParams*) self->params;
    AltCalibrate* biases = (AltCalibrate*)params->biases; 
    AltCalibrateContext* context = (AltCalibrateContext*) self->context;
    
    biases->alt_bias = (context->alt_max + context->alt_min)/2;

}