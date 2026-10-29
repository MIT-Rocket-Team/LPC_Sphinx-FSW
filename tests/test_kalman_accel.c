// Host-side test for the Kalman accel update.
// Build:  make -f host.mk && gcc <includes> tests/test_kalman_accel.c <objects except host_main/host_io/host_state_machine> -lm
#include <stdio.h>
#include <math.h>
#include "platform_runtime.h"
#include "states_config.h"
#include "sphinx_data.h"
#include "kalman.h"

extern kalman_state ekf_state;
extern Algorithm alg_ekf_update_accel;

static int8_t ok(void) { return 0; }
static int8_t okr(AltimeterReadings *r) { (void)r; return 0; }
static SphinxIO io = { .altimeter_init = ok, .altimeter_read = okr, .altimeter_tof_init = ok, .altimeter_tof_read = okr };
static PlatformRuntime rt = { .io = &io, .enable_threads = false };
static int failures = 0;

#define CHECK(cond, ...) do { printf("%s  ", (cond) ? "PASS" : "FAIL"); printf(__VA_ARGS__); printf("\n"); if (!(cond)) failures++; } while (0)
#define DEG (180.0 / M_PI)

static void reset(double tilt_deg) {
    state_setup(&rt);                         // re-inits ekf_state + P
    VehicleState *e = sphinx_data.state_est;
    *e = (VehicleState){ .qw = cos(tilt_deg / DEG / 2), .qz = sin(tilt_deg / DEG / 2) };   // tilt about z
}
static void feed(int32_t ax, int32_t ay, int32_t az, int n) {
    for (int k = 0; k < n; k++) {
        sphinx_data.imu_readings->accel_mg[0] = ax;
        sphinx_data.imu_readings->accel_mg[1] = ay;
        sphinx_data.imu_readings->accel_mg[2] = az;
        sphinx_data.imu_readings->available = true;
        alg_ekf_update_accel.loop(&alg_ekf_update_accel, &rt);
    }
}
static double tilt(void) { VehicleState *e = sphinx_data.state_est; return 2 * atan2(e->qz, e->qw) * DEG; }
static double qnorm(void) { VehicleState *e = sphinx_data.state_est; return sqrt(e->qw*e->qw + e->qx*e->qx + e->qy*e->qy + e->qz*e->qz); }
static int finite_state(void) {
    VehicleState *e = sphinx_data.state_est;
    for (int i = 0; i < 81; i++) if (!isfinite(ekf_state.covariance[i])) return 0;
    return isfinite(e->qw) && isfinite(e->qx) && isfinite(e->qy) && isfinite(e->qz);
}

int main(void) {
    // 0. wiring: params must point at the control_output struct itself
    reset(0);
    CHECK(alg_ekf_update_accel.params == NULL || alg_ekf_update_accel.params == (const void *)sphinx_data.controller_output,
          "params points at controller_output (params=%p, controller_output=%p)", alg_ekf_update_accel.params, (void *)sphinx_data.controller_output);

    // 1. level + level reading -> stays level, no NaN, quaternion stays unit length
    reset(0); feed(-1000, 0, 0, 50);
    CHECK(fabs(tilt()) < 0.5 && finite_state() && fabs(qnorm() - 1) < 1e-6, "level stays level: tilt=%.3f deg |q|=%.6f", tilt(), qnorm());

    // 2. start 20 deg off, level reading -> converges back toward 0
    reset(20); feed(-1000, 0, 0, 40);
    CHECK(fabs(tilt()) < 2.0, "20 deg error corrected by level reading: tilt now %.2f deg", tilt());

    // 3. start level, reading tilted 20 deg -> estimate moves toward 20 deg (same axis)
    reset(0); feed((int32_t)(-1000 * cos(20 / DEG)), (int32_t)(-1000 * sin(20 / DEG)), 0, 40);
    CHECK(fabs(fabs(tilt()) - 20) < 3.0, "follows a 20 deg tilted reading: tilt now %.2f deg", tilt());

    // 4. attitude uncertainty shrinks after updates
    reset(0); double p0 = ekf_state.covariance[8 * 9 + 8]; feed(-1000, 0, 0, 20);
    CHECK(ekf_state.covariance[8 * 9 + 8] < p0, "P(phi_z) shrinks: %.4g -> %.4g", p0, ekf_state.covariance[8 * 9 + 8]);

    // 5. covariance stays symmetric
    double asym = 0; for (int i = 0; i < 9; i++) for (int j = 0; j < 9; j++) asym = fmax(asym, fabs(ekf_state.covariance[i*9+j] - ekf_state.covariance[j*9+i]));
    CHECK(asym < 1e-9, "P symmetric (max asym %.2g)", asym);

    // 6. +1g convention (what a real accelerometer at rest likely reports) -- informational
    reset(20); feed(+1000, 0, 0, 40);
    printf("INFO  +1g level reading from 20 deg: tilt now %.2f deg (should also be ~0 if the sign convention is right)\n", tilt());

    printf("\n%d failure(s)\n", failures);
    return failures != 0;
}
