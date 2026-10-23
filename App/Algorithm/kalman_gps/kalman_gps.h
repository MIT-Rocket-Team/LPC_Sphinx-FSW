#ifndef __KALMAN_GPS_H__
#define __KALMAN_GPS_H__
#include <algorithm.h>
#include <kalman.h>
#include <sphinx_data.h>

// constants for the GPS update
typedef struct {
    const kalman_config *config;   // filter noise (uses gps_cov)
    // uint8_t min_fix_quality;       // ignore fixes below this
    // uint8_t min_sats;              // ignore fixes with fewer satellites
} KalmanGpsConfig;

// typedef struct {
//     kalman_state *ekf;             // shared filter
//     double lat0_deg, lon0_deg;     // local origin = first good fix
//     bool origin_set;
// } KalmanGpsContext;

void gps_read_init(Algorithm *alg, kalman_state* state, const KalmanGpsConfig *config, GpsReadings *readings);

void gps_read_start(Algorithm *self, PlatformRuntime *runtime);
void gps_read_loop(Algorithm *self, PlatformRuntime *runtime);
void gps_read_stop(Algorithm *self, PlatformRuntime *runtime);
#endif