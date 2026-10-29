// Host-side test for the CURRENT Kalman GPS update (gps_read_loop as of 80c2ddb).
// Readings are already local metres. Mapping under test: north -> py, east -> -pz.
// No fix-quality / satellite / freshness gating is tested because the loop doesn't do any yet.
#include <stdio.h>
#include <math.h>
#include "platform_runtime.h"
#include "states_config.h"
#include "sphinx_data.h"
#include "kalman.h"

extern kalman_state ekf_state;
extern Algorithm alg_ekf_update_gps;

static int8_t ok(void) { return 0; }
static int8_t okr(AltimeterReadings *r) { (void)r; return 0; }
static SphinxIO io = { .altimeter_init = ok, .altimeter_read = okr, .altimeter_tof_init = ok, .altimeter_tof_read = okr };
static PlatformRuntime rt = { .io = &io, .enable_threads = false };
static int failures = 0;
#define CHECK(cond, ...) do { printf("%s  ", (cond) ? "PASS" : "FAIL"); printf(__VA_ARGS__); printf("\n"); if (!(cond)) failures++; } while (0)
#define P(r, c) ekf_state.covariance[(r) * 9 + (c)]

static VehicleState *e;
static void reset(void) {
    state_setup(&rt);                                   // re-inits ekf_state + diagonal P
    *sphinx_data.state_est = (VehicleState){ .qw = 1.0 };
    *sphinx_data.gps_readings = (GpsReadings){0};
    e = sphinx_data.state_est;
}
static void fix(double north, double east, int n) {
    for (int k = 0; k < n; k++) {
        sphinx_data.gps_readings->north_m = north;
        sphinx_data.gps_readings->east_m = east;
        alg_ekf_update_gps.loop(&alg_ekf_update_gps, &rt);
    }
}
static double qnorm(void) { return sqrt(e->qw*e->qw + e->qx*e->qx + e->qy*e->qy + e->qz*e->qz); }
static int finite_P(void) { for (int i = 0; i < 81; i++) if (!isfinite(ekf_state.covariance[i])) return 0; return 1; }
static double max_asym(void) {
    double a = 0;
    for (int i = 0; i < 9; i++) for (int j = 0; j < 9; j++) a = fmax(a, fabs(P(i, j) - P(j, i)));
    return a;
}

int main(void) {
    // 1. wiring
    reset();
    CHECK(alg_ekf_update_gps.params == (const void *)sphinx_data.gps_readings, "params points at gps_readings");

    // 2. north fix -> py
    reset(); fix(10, 0, 30);
    CHECK(fabs(e->py - 10) < 0.1 && fabs(e->pz) < 1e-9, "10 m north -> py=%.4f pz=%.4f", e->py, e->pz);

    // 3. east fix -> -pz
    reset(); fix(0, 5, 30);
    CHECK(fabs(e->pz + 5) < 0.1 && fabs(e->py) < 1e-9, "5 m east -> py=%.4f pz=%.4f (z = west)", e->py, e->pz);
    
    // 4. GPS leaves altitude and attitude alone (diagonal P => no cross-coupling)
    CHECK(fabs(e->px) < 1e-12 && fabs(qnorm() - 1) < 1e-9 && fabs(e->qw - 1) < 1e-9,
          "px=%.3g untouched, q=(%.6f,%.3g,%.3g,%.3g) |q|=%.9f", e->px, e->qw, e->qx, e->qy, e->qz, qnorm());

    // 5. horizontal-position uncertainty shrinks
    reset(); double py0 = P(1, 1), pz0 = P(2, 2); fix(0, 0, 10);
    CHECK(P(1, 1) < py0 && P(2, 2) < pz0, "P(py) %.4g -> %.4g, P(pz) %.4g -> %.4g", py0, P(1, 1), pz0, P(2, 2));

    // 6. P stays symmetric and finite
    CHECK(finite_P() && max_asym() < 1e-9, "P finite and symmetric (max asym %.2g)", max_asym());

    // 7. correlation: if py and vy are correlated, a north fix should also move vy
    reset(); P(1, 4) = P(4, 1) = 0.05; fix(10, 0, 1);
    CHECK(e->vy > 0, "py/vy correlated -> vy nudged to %.4f by one north fix", e->vy);

    printf("\n%d failure(s)\n", failures);
    return failures != 0;
}
