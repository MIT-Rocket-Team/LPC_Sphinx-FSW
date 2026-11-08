// Host-side test for EkfPredict (instance alg_ekf_predict).
#include <stdio.h>
#include <math.h>
#include "platform_runtime.h"
#include "states_config.h"
#include "sphinx_data.h"
#include "kalman.h"
#include "config.h"

extern kalman_state ekf_state;
extern Algorithm alg_ekf_predict;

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
    *sphinx_data.imu_readings = (ImuReadings){0};
    *sphinx_data.controller_output = (struct control_output){0};
    e = sphinx_data.state_est;
}
static void run(int n) { for (int k = 0; k < n; k++) alg_ekf_predict.loop(&alg_ekf_predict, &rt); }

int main(void) {
    const double dt = ekf_predict_config.dt;

    reset();
    CHECK(alg_ekf_predict.context == &ekf_state && alg_ekf_predict.configs == &ekf_predict_config, "context = ekf_state, configs = ekf_predict_config (dt = %.3f s)", dt);

    reset(); run(30);
    double t = 30 * dt;
    CHECK(fabs(e->vx + 9.81 * t) < 1e-9, "free fall: vx=%.4f m/s after %.2f s (expect %.4f)", e->vx, t, -9.81 * t);
    CHECK(e->px < -4.0 && e->px > -5.5, "free fall: px=%.3f m (~ -0.5 g t^2 = %.3f)", e->px, -0.5 * 9.81 * t * t);
    CHECK(fabs(e->py) < 1e-12 && fabs(e->pz) < 1e-12, "no sideways drift: py=%g pz=%g", e->py, e->pz);

    reset();
    sphinx_data.imu_readings->gyro_mdps[0] = 90000;
    run(30);
    double ang = 2 * acos(fmin(1.0, fabs(e->qw))) * 180 / M_PI, expect = 90.0 * 30 * dt;
    double qn = sqrt(e->qw*e->qw + e->qx*e->qx + e->qy*e->qy + e->qz*e->qz);
    CHECK(fabs(ang - expect) < 0.05 && fabs(e->qy) < 1e-9 && fabs(e->qz) < 1e-9, "gyro 90 deg/s for %.2f s -> %.2f deg about x (expect %.2f)", 30 * dt, ang, expect);
    CHECK(fabs(qn - 1) < 1e-9, "|q| = %.12f", qn);

    reset();
    double p_py0 = ekf_state.covariance[1*9+1];
    run(30);
    double asym = 0; for (int i = 0; i < 9; i++) for (int j = 0; j < 9; j++) asym = fmax(asym, fabs(ekf_state.covariance[i*9+j] - ekf_state.covariance[j*9+i]));
    CHECK(ekf_state.covariance[1*9+1] > p_py0 && ekf_state.covariance[1*9+4] > 0, "P(py) %.3f -> %.3f, P(py,vy) = %.4f", p_py0, ekf_state.covariance[1*9+1], ekf_state.covariance[1*9+4]);
    CHECK(asym < 1e-12, "P symmetric (max asym %.2g)", asym);

    reset(); { EkfPredictParams *p = (EkfPredictParams *)alg_ekf_predict.params; struct control_output *save = p->controller_output; p->controller_output = NULL; run(1); p->controller_output = save; }
    CHECK(fabs(e->vx + 9.81 * dt) < 1e-9, "NULL controller_output treated as zero thrust: vx=%.4f", e->vx);

    int in_idle = 0; for (size_t i = 0; i < idle_state.algorithm_count; i++) if (idle_state.algorithms[i] == &alg_ekf_predict) in_idle = 1;
    int slot = -1; for (size_t i = 0; i < startup_state.algorithm_count; i++) if (startup_state.algorithms[i] == &alg_ekf_predict) { slot = (int)i; break; }
    CHECK(!in_idle && slot == 1, "alg_ekf_predict not in idle, slot %d in startup_state (before the updates)", slot);

    printf("\n%d failure(s)\n", failures);
    return failures != 0;
}