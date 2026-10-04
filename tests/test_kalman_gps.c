// Host-side test for the Kalman GPS update. Readings are already local metres.
#include <stdio.h>
#include <math.h>
#include "platform_runtime.h"
#include "states_config.h"
#include "sphinx_data.h"
#include "kalman.h"

extern kalman_state ekf_state;
extern Algorithm alg_kalman_gps;

static int8_t ok(void) { return 0; }
static int8_t okr(AltimeterReadings *r) { (void)r; return 0; }
static SphinxIO io = { .altimeter_init = ok, .altimeter_read = okr, .altimeter_tof_init = ok, .altimeter_tof_read = okr };
static PlatformRuntime rt = { .io = &io, .enable_threads = false };
static int failures = 0;
#define CHECK(cond, ...) do { printf("%s  ", (cond) ? "PASS" : "FAIL"); printf(__VA_ARGS__); printf("\n"); if (!(cond)) failures++; } while (0)

static VehicleState *e;
static void reset(void) {
    state_setup(&rt);
    *sphinx_data.state_est = (VehicleState){ .qw = 1.0 };
    *sphinx_data.gps_readings = (GpsReadings){0};
    e = sphinx_data.state_est;
}
static void fix(double north, double east, uint8_t quality, uint8_t sats) {
    GpsReadings *g = sphinx_data.gps_readings;
    g->north_m = north; g->east_m = east; g->fix_quality = quality; g->num_sats = sats; g->fresh = true;
    alg_kalman_gps.loop(&alg_kalman_gps, &rt);
}

int main(void) {
    reset();
    CHECK(alg_kalman_gps.params == (const void *)sphinx_data.gps_readings, "params points at gps_readings");

    reset(); sphinx_data.gps_readings->north_m = 10; sphinx_data.gps_readings->fix_quality = 1; sphinx_data.gps_readings->num_sats = 8;
    alg_kalman_gps.loop(&alg_kalman_gps, &rt);
    CHECK(e->py == 0, "stale reading (fresh=false) ignored: py=%.3f", e->py);

    reset(); fix(10, 0, 0, 8);
    CHECK(e->py == 0 && !sphinx_data.gps_readings->fresh, "no-fix reading ignored, fresh consumed: py=%.3f", e->py);
    reset(); fix(10, 0, 1, 3);
    CHECK(e->py == 0, "3 satellites ignored: py=%.3f", e->py);

    reset(); for (int k = 0; k < 30; k++) fix(10, 0, 1, 8);
    CHECK(fabs(e->py - 10) < 0.5 && fabs(e->pz) < 0.5, "10 m north -> py=%.3f pz=%.3f", e->py, e->pz);

    reset(); for (int k = 0; k < 30; k++) fix(0, 5, 1, 8);
    CHECK(fabs(e->pz + 5) < 0.5 && fabs(e->py) < 0.5, "5 m east -> py=%.3f pz=%.3f (z = west)", e->py, e->pz);

    double qn = sqrt(e->qw*e->qw + e->qx*e->qx + e->qy*e->qy + e->qz*e->qz);
    double asym = 0; for (int i = 0; i < 9; i++) for (int j = 0; j < 9; j++) asym = fmax(asym, fabs(ekf_state.covariance[i*9+j] - ekf_state.covariance[j*9+i]));
    CHECK(isfinite(e->py) && fabs(qn - 1) < 1e-9 && fabs(e->px) < 1e-9 && asym < 1e-9, "finite, |q|=%.9f, px=%.3g (GPS leaves altitude alone), P asym=%.2g", qn, e->px, asym);

    printf("\n%d failure(s)\n", failures);
    return failures != 0;
}
