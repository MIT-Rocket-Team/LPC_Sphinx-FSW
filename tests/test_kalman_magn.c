// Host-side test for the Kalman magnetometer update.
// Frame: x up, y north, z west. Readings are generated from kalman_magn_config.r_N,
// so the test doesn't depend on the placeholder field values.
#include <stdio.h>
#include <math.h>
#include "platform_runtime.h"
#include "states_config.h"
#include "sphinx_data.h"
#include "kalman.h"
#include "config.h"
#include "quaternion.h"

extern kalman_state ekf_state;
extern Algorithm alg_kalman_magn;

static int8_t ok(void) { return 0; }
static int8_t okr(AltimeterReadings *r) { (void)r; return 0; }
static SphinxIO io = { .altimeter_init = ok, .altimeter_read = okr, .altimeter_tof_init = ok, .altimeter_tof_read = okr };
static PlatformRuntime rt = { .io = &io, .enable_threads = false };
static int failures = 0;
#define CHECK(cond, ...) do { printf("%s  ", (cond) ? "PASS" : "FAIL"); printf(__VA_ARGS__); printf("\n"); if (!(cond)) failures++; } while (0)
#define DEG (180.0 / M_PI)
#define P(r, c) ekf_state.covariance[(r) * 9 + (c)]

static VehicleState *e;
// estimate starts at heading_deg (rotation about x = up)
static void reset(double heading_deg) {
    state_setup(&rt);                                   // re-inits ekf_state + diagonal P
    *sphinx_data.magn_readings = (MagnReadings){0};
    e = sphinx_data.state_est;
    *e = (VehicleState){ .qw = cos(heading_deg / DEG / 2), .qx = sin(heading_deg / DEG / 2) };
}
// feed n readings a magnetometer would report if the vehicle's true heading were heading_deg
static void feed(double heading_deg, double field_mgauss, int n) {
    double q_true[4] = { cos(heading_deg / DEG / 2), sin(heading_deg / DEG / 2), 0, 0 };
    double Q[9];
    quaternion_Q(q_true, Q);
    const double *r_N = kalman_magn_config.r_N;
    double r_len = sqrt(r_N[0]*r_N[0] + r_N[1]*r_N[1] + r_N[2]*r_N[2]);
    for (int k = 0; k < n; k++) {
        for (int i = 0; i < 3; i++) {                   // body = Q(q_true)^T * r_N
            double b = (Q[0*3+i] * r_N[0] + Q[1*3+i] * r_N[1] + Q[2*3+i] * r_N[2]) / r_len;
            sphinx_data.magn_readings->magn_mg[i] = (int16_t)lround(b * field_mgauss);
        }
        alg_kalman_magn.loop(&alg_kalman_magn, &rt);
    }
}
static double heading(void) { return 2 * atan2(e->qx, e->qw) * DEG; }
static double qnorm(void) { return sqrt(e->qw*e->qw + e->qx*e->qx + e->qy*e->qy + e->qz*e->qz); }
static int finite_state(void) {
    for (int i = 0; i < 81; i++) if (!isfinite(ekf_state.covariance[i])) return 0;
    return isfinite(e->qw) && isfinite(e->qx) && isfinite(e->qy) && isfinite(e->qz);
}
static double max_asym(void) {
    double a = 0;
    for (int i = 0; i < 9; i++) for (int j = 0; j < 9; j++) a = fmax(a, fabs(P(i, j) - P(j, i)));
    return a;
}

int main(void) {
    // 1. wiring
    reset(0);
    CHECK(alg_kalman_magn.params == (const void *)sphinx_data.magn_readings, "params points at magn_readings");

    // 2. level + matching reading -> stays level, unit quaternion, no NaN
    reset(0); feed(0, 500, 50);
    CHECK(fabs(heading()) < 0.5 && finite_state() && fabs(qnorm() - 1) < 1e-6,
          "level stays level: heading=%.3f deg |q|=%.6f", heading(), qnorm());

    // 3. estimate 20 deg off in heading, reading says 0 -> converges back
    reset(20); feed(0, 500, 40);
    CHECK(fabs(heading()) < 2.0, "20 deg heading error corrected: heading now %.2f deg", heading());

    // 4. estimate 0, reading rotated 20 deg -> follows to 20
    reset(0); feed(20, 500, 40);
    CHECK(fabs(heading() - 20) < 3.0, "follows a 20 deg heading reading: heading now %.2f deg", heading());

    // 5. field strength doesn't matter (reading is normalised to a unit vector)
    reset(20); feed(0, 250, 40); double h_weak = heading();
    reset(20); feed(0, 1000, 40); double h_strong = heading();
    CHECK(fabs(h_weak - h_strong) < 0.5, "same result at 250 and 1000 mG: %.3f vs %.3f deg", h_weak, h_strong);

    // 6. heading uncertainty shrinks
    reset(0); double p0 = P(6, 6); feed(0, 500, 20);
    CHECK(P(6, 6) < p0, "P(phi_x) shrinks: %.4g -> %.4g", p0, P(6, 6));

    // 7. P stays symmetric and finite
    CHECK(finite_state() && max_asym() < 1e-9, "P finite and symmetric (max asym %.2g)", max_asym());

    // 8. all-zero reading (no data yet) must be ignored, not turned into NaN
    reset(0); feed(0, 0, 1);
    CHECK(finite_state() && fabs(heading()) < 1e-9, "zero reading ignored: heading=%.3g finite=%d", heading(), finite_state());

    printf("\n%d failure(s)\n", failures);
    return failures != 0;
}
