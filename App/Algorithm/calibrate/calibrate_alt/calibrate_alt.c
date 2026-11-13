#include "calibrate_alt.h"
#include "states_config.h"

static AltCalibrateContext alt_calibrate_context = (AltCalibrateContext) {.alt_total=0, .num_packets=0, .max_packets=1813};

void alt_calibrate_init(Algorithm* alg, AltCalibrateParams* params) {
    alg->start = alt_calibrate_start; 
    alg->loop = alt_calibrate_loop; 
    alg->stop = alt_calibrate_stop;

    alg->params = params;
    alg->context = &alt_calibrate_context;
    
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
    
    context-> alt_total += alt_readings->altitude_meters;
    context-> num_packets += 1;

    if (context->num_packets > context->max_packets) runtime->request_transition(runtime->state_machine_ctx, &idle_state);


}

void alt_calibrate_stop(Algorithm *self, PlatformRuntime *runtime) {
    AltCalibrateParams* params = (AltCalibrateParams*) self->params;
    AltCalibrate* biases = (AltCalibrate*)params->biases; 
    AltCalibrateContext* context = (AltCalibrateContext*) self->context;
    
    biases->alt_bias = (context->alt_total)/context->num_packets;

}