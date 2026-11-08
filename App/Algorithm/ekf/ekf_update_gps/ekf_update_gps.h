#ifndef __KALMAN_GPS_H__
#define __KALMAN_GPS_H__
#include "algorithm.h"
#include "sphinx_data.h"
#include "kalman_utils.h"

// constants for the GPS update
typedef struct {
    const kalman_config *config;   // filter noise (uses gps_cov)
    uint8_t min_fix_quality;       // ignore fixes below this
    uint8_t min_sats;              // ignore fixes with fewer satellites
} KalmanGpsConfig;

void gps_update_init(Algorithm *alg, kalman_state* state, const KalmanGpsConfig *config, GpsReadings *readings);

void gps_update_start(Algorithm *self, PlatformRuntime *runtime);
void gps_update_loop(Algorithm *self, PlatformRuntime *runtime);
void gps_update_stop(Algorithm *self, PlatformRuntime *runtime);
#endif