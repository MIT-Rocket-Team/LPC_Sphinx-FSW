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
extern Algorithm alg_ekf_update_magn;
extern Algorithm alg_ekf_update_accel;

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
        alg_ekf_update_magn.loop(&alg_ekf_update_magn, &rt);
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
    CHECK(alg_ekf_update_magn.params == (const void *)sphinx_data.magn_readings, "params points at magn_readings");

    // 2. level + matching reading -> stays level, unit quaternion, no NaN
    reset(0); feed(0, 500, 50);
    CHECK(fabs(heading()) < 0.5 && finite_state() && fabs(qnorm() - 1) < 1e-6,
          "level stays level: heading=%.3f deg |q|=%.6f", heading(), qnorm());

    // 3. magn alone fully corrects an error about an axis perpendicular to r_N
    //    (rotation *about* r_N is invisible to a magnetometer)
    {
        const double *r = kalman_magn_config.r_N;
        double a[3] = { 0, r[2], -r[1] };                    // r_N x (1,0,0)
        double n = sqrt(a[1]*a[1] + a[2]*a[2]); a[1] /= n; a[2] /= n;
        state_setup(&rt); e = sphinx_data.state_est;
        double s = sin(20 / DEG / 2);
        *e = (VehicleState){ .qw = cos(20 / DEG / 2), .qx = a[0]*s, .qy = a[1]*s, .qz = a[2]*s };
        feed(0, 500, 40);
        double err = 2 * acos(fmin(1, fabs(e->qw))) * DEG;
        CHECK(err < 1.0, "20 deg error perpendicular to field corrected: %.2f deg left", err);
    }

    // 4. accel + magn together correct a 20 deg heading error (gravity fixes tilt, magn fixes heading)
    reset(20);
    for (int k = 0; k < 200; k++) {
        sphinx_data.imu_readings->accel_mg[0] = -1000;       // level, at rest (same convention as test_kalman_accel)
        sphinx_data.imu_readings->accel_mg[1] = 0;
        sphinx_data.imu_readings->accel_mg[2] = 0;
        sphinx_data.imu_readings->available = true;
        alg_ekf_update_accel.loop(&alg_ekf_update_accel, &rt);
        feed(0, 500, 1);
    }
    CHECK(fabs(heading()) < 1.0, "accel+magn correct 20 deg heading error: heading now %.2f deg", heading());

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
