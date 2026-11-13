#include "alg_generic_pid_update.h"
#include "quaternion.h"
// #include "../LinearAlgebra/declareFunctions.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include "states_config.h"
#include "config.h"

// Persistent static context instance allocated in RAM
// static PID_context pid_context_instance;
// extern PID_state state_pid_alt;
// extern PID_state state_pid_y_pos;
// extern PID_state state_pid_z_pos;

// extern PID_config y_tilt_config;
// extern PID_config z_tilt_config;

// RAM allocation for shared kinematics buffer declared in header
KinematicsBuffer kinematics_buffer;

static void compute_frame_kinematics(Kinematics_Params* params) {
    const VehicleState *ref = sphinx_data.state_ref;
    const VehicleState *est = sphinx_data.state_est;
    if (!ref || !est) return;

    // 1. Raw position errors
    kinematics_buffer.x_error = ref->px - est->px;
    kinematics_buffer.y_error = ref->py - est->py;
    kinematics_buffer.z_error = ref->pz - est->pz;

    // 2. Vertical efficiency calculation
    double quat[4] = { est->qw, est->qx, est->qy, est->qz };
    double quat_Q_mat[9];
    quaternion_Q(quat, quat_Q_mat);

    double e1[3] = {1.0, 0.0, 0.0};
    double thrust_dir_world[3];
    mul(quat_Q_mat, e1, 0, thrust_dir_world, 3, 3, 1);

    double eff = thrust_dir_world[0];
    if (eff < 0.5) eff = 0.5;
    if (eff > 1.0) eff = 1.0;
    kinematics_buffer.vertical_efficiency = eff;

    // 3. Read outer-loop PID outputs to build target quaternion
    double thrust  = params->state_pid_alt->prevOutput;
    // TODO: when not just hovering, init these values to nonzero (idk if the below are correct tho)
    // Also, be careful, since this will be one cycle behind, which is quite tragic...
    double theta_z = 0; // params->state_pid_y_pos->prevOutput;
    double theta_y = 0; // -params->state_pid_z_pos->prevOutput;

    double q_des[4] = {1.0, 0.0, theta_y / 2.0, theta_z / 2.0};
    double norm_q_des = sqrt(q_des[0]*q_des[0] + q_des[1]*q_des[1] + q_des[2]*q_des[2] + q_des[3]*q_des[3]);
    if (norm_q_des > 0.0) {
        q_des[0] /= norm_q_des; q_des[1] /= norm_q_des;
        q_des[2] /= norm_q_des; q_des[3] /= norm_q_des;
    }

    // 4. Attitude error quaternion math
    double q_est[4] = { est->qw, est->qx, est->qy, est->qz };
    double q_est_R_trans[16], q_error[4];
    quaternion_R(q_est, q_est_R_trans); // TODO: this might be wrong and cause cross-coupling; should be quaternion_L?
    tran(q_est_R_trans, 4, 4);

    mul(q_est_R_trans, q_des, 0, q_error, 4, 4, 1);

    if (q_error[0] < 0.0) {
        q_error[0] = -q_error[0]; q_error[1] = -q_error[1];
        q_error[2] = -q_error[2]; q_error[3] = -q_error[3];
    }

    // 5. Output attitude errors and dynamic tilt scale factors
    kinematics_buffer.v1_error = 2.0 * q_error[1];
    kinematics_buffer.v2_error = 2.0 * q_error[2];
    kinematics_buffer.v3_error = 2.0 * q_error[3];

    double min_thrust_floor = 0.05;
    double effective_thrust = (thrust < min_thrust_floor) ? min_thrust_floor : thrust;

    kinematics_buffer.tilt_scale_y = effective_thrust * y_tilt_config.tilt_L;
    kinematics_buffer.tilt_scale_z = effective_thrust * z_tilt_config.tilt_L;
}


double pid_update(
    PID_state* pid_state,
    const PID_config* config,
    double error,
    PID_DerivMode deriv_mode,
    const double* deriv_ptr,
    double output_scale_factor
) {
    //null state or config check
    if (!pid_state || !config) return 0.0;

    double dt = config->dt;
    //prevent division by 0
    if (dt <= 1e-6) return 0.0;

    // 1. Proportional Term
    pid_state->P = config->kP * error;

    // 2. Integral Term Accumulation
    pid_state->I += config->kI * error * dt;

    // 3. Derivative Term
    if (deriv_mode == PID_DERIV_EXTERNAL_PTR && deriv_ptr != NULL) {
        //convert millideg/sec to rad/sec
        double rate_rad = (*deriv_ptr) * (3.14159265358979323846 / 180000.0) ;
        pid_state->D = config->kD * (-rate_rad);
    } else {
        pid_state->D = (config->kD * (error - pid_state->prevError) + config->tau_d * pid_state->prevDeriv) / (config->tau_d + dt);
    }

    double unclipped_output = pid_state->P + pid_state->I + pid_state->D;

    if (output_scale_factor > 1e-6) {
        unclipped_output /= output_scale_factor;
    }

    // 4. Clamping and Anti-Windup
    double clipped_output;
    double output_error = 0.0;

    if (unclipped_output < config->output_min) {
        clipped_output = config->output_min;
        output_error = clipped_output - unclipped_output;
    } else if (unclipped_output > config->output_max) {
        clipped_output = config->output_max;
        output_error = clipped_output - unclipped_output;
    } else {
        clipped_output = unclipped_output;
    }

    // Convert output error back to unscaled integral units
    if (output_scale_factor > 1e-6) {
        output_error *= output_scale_factor;
    }


    pid_state->I += config->tau * output_error * dt;

    // Save state history
    pid_state->prevError  = error;
    pid_state->prevDeriv  = pid_state->D;
    pid_state->prevOutput = clipped_output;

    return clipped_output;
}
//moved outside PID loop to prevent repetition of kinematics 6 times.
void kinematics_loop(Algorithm *self, PlatformRuntime *runtime) {
    (void)self;
    (void)runtime;
    compute_frame_kinematics((Kinematics_Params*) self->params);
}

void kinematics_init(Algorithm *alg, Kinematics_Params* params) {
    if (!alg) return;
    alg->start = NULL;
    alg->loop  = kinematics_loop;
    alg->stop  = NULL;
    alg->params = params;
    alg->thread_idx = THREAD_50HZ;
}

void generic_pid_update_init(Algorithm* alg, const PID_config* config, PID_state* state, PID_params *params) {
    if (!alg) return;

    alg->start = generic_pid_update_start;
    alg->loop = generic_pid_update_loop;
    alg->stop = generic_pid_update_stop;
    alg->context = state;  //state is our dynamic memory
    alg->configs = config;
    alg->params = params;
    alg->thread_idx = THREAD_50HZ;
    memset(state, 0, sizeof(PID_state)); // TODO: memsetting to zero will cause unintended behavior (a "kick" whenever states transition. We should either change states to not stop/start, or change this to not memset)

}

void generic_pid_update_start(Algorithm *self, PlatformRuntime *runtime) {
    (void)runtime;
    if (!self || !self->context) return;
    printf("PID start...\r\n");

    PID_state *state = (PID_state*)self->context;
    // memset(state, 0, sizeof(PID_state)); // TODO: memsetting to zero will cause unintended behavior (a "kick" whenever states transition. We should either change states to not stop/start, or change this to not memset)
}

void generic_pid_update_loop(Algorithm *self, PlatformRuntime *runtime) {
    (void)runtime;
    printf("PID Looping...\r\n");
    if (!self || !self->configs || !self->context) return;

    const PID_config *config = (const PID_config*)self->configs;
    const PID_params  *params  = (const PID_params*)self->params;
    PID_state *state     = (PID_state*)self->context;


    double error = (params->error_src != NULL) ? *(params->error_src) : 0.0;
    double scale = (params->scale_factor != NULL) ? *(params->scale_factor) : 1.0;

    // Run core single-axis math
    pid_update(
        state,
        config,
        error,
        params->deriv_mode,
        params->gyro_rate_ptr,
        scale
    );
}

void generic_pid_update_stop(Algorithm *self, PlatformRuntime *runtime) {
    (void)runtime;
    if (!self || !self->context) return;

    PID_state *state = (PID_state*)self->context;
    memset(state, 0, sizeof(PID_state));
}
