#ifndef __READ_GPS_H__
#define __READ_GPS_H__

#include <stdbool.h>
#include "algorithm.h"
#include "sphinx_data.h"
#include "kalman_utils.h"
#include <math.h>

typedef struct {
    const kalman_config *config;   // filter noise (uses gps_cov)
    double base_alpha;
    uint8_t sats_min;              // below this, the position is unusable
    uint8_t sats_full;             // at or above this, no satellite penalty
    double sats_floor;             // weight at sats_min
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

static double gps_alpha(const GpsLpfConfig *config, GpsReadings *gps_readings);

#endif