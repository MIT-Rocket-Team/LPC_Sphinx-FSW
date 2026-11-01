#ifndef __READ_GPS_H__
#define __READ_GPS_H__

#include <stdbool.h>
#include "algorithm.h"
#include "sphinx_data.h"
#include "kalman_utils.h"

typedef struct {
    const kalman_config *config;   // filter noise (uses gps_cov)
    uint8_t min_fix_quality;       // ignore fixes below this
    uint8_t min_sats;              // ignore fixes with fewer satellites
    double alpha;
} GpsLpfConfig;

typedef struct {
    double north_filtered_m; 
    double east_filtered_m; 
    bool initialized;
} GpsLpfState;

void gps_read_init(Algorithm* alg, GpsReadings* gps_readings, const GpsLpfConfig* config, GpsLpfState* state);

void gps_read_start(Algorithm *self, PlatformRuntime *runtime);
void gps_read_loop(Algorithm *self, PlatformRuntime *runtime);
void gps_read_stop(Algorithm *self, PlatformRuntime *runtime);

#endif