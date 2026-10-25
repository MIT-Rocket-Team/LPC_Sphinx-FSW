// Host-side test for the altimeter EKF update.
#include <stdio.h>
#include <math.h>
#include "platform_runtime.h"
#include "states_config.h"
#include "sphinx_data.h"
#include "kalman.h"

extern kalman_state ekf_state;
extern Algorithm alg_ekf_update_alt;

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
    *sphinx_data.baro_readings = (AltimeterReadings){0};
    e = sphinx_data.state_est;
}
static void baro(double m) { sphinx_data.baro_readings->altitude_meters = m; sphinx_data.baro_readings->available = true; alg_ekf_update_alt.loop(&alg_ekf_update_alt, &rt); }

int main(void) {
    reset();
    CHECK(alg_ekf_update_alt.params == (const void *)sphinx_data.baro_readings && alg_ekf_update_alt.context == &ekf_state, "params = baro_readings, context = ekf_state");

    reset(); sphinx_data.baro_readings->altitude_meters = 10; alg_ekf_update_alt.loop(&alg_ekf_update_alt, &rt);
    CHECK(e->px == 0, "reading not available -> ignored (px=%.3f)", e->px);

    reset(); baro(10);
    CHECK(!sphinx_data.baro_readings->available, "available consumed after use");

    reset(); for (int k = 0; k < 30; k++) baro(10);
    CHECK(fabs(e->px - 10) < 0.1 && fabs(e->py) < 1e-12 && fabs(e->pz) < 1e-12, "10 m reading -> px=%.3f (py=%g pz=%g)", e->px, e->py, e->pz);

    reset(); double p0 = ekf_state.covariance[0]; baro(0);
    CHECK(ekf_state.covariance[0] < p0 && ekf_state.covariance[1*9+1] == 1.0, "P(px) %.3f -> %.4f, P(py) untouched", p0, ekf_state.covariance[0]);

    double qn = sqrt(e->qw*e->qw + e->qx*e->qx + e->qy*e->qy + e->qz*e->qz), asym = 0;
    for (int i = 0; i < 9; i++) for (int j = 0; j < 9; j++) asym = fmax(asym, fabs(ekf_state.covariance[i*9+j] - ekf_state.covariance[j*9+i]));
    CHECK(fabs(qn - 1) < 1e-12 && asym < 1e-12, "|q| = %.12f, P symmetric (%.2g)", qn, asym);

    // with predict: px-vx correlation lets the altimeter pull velocity too
    extern Algorithm alg_ekf_predict;
    reset(); for (int k = 0; k < 30; k++) alg_ekf_predict.loop(&alg_ekf_predict, &rt);
    double vx_before = e->vx; for (int k = 0; k < 5; k++) baro(0);
    CHECK(e->vx > vx_before, "after 1 s of predicted free fall, altimeter at 0 m pulls vx up: %.3f -> %.3f m/s", vx_before, e->vx);

    printf("\n%d failure(s)\n", failures);
    return failures != 0;
}
