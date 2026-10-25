#include "alg_generic_pid_update.h"
#include "quaternion.h"
// #include "../LinearAlgebra/declareFunctions.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>

// Persistent static context instance allocated in RAM
// static PID_context pid_context_instance;

// =========================================================================
// Internal Helper Functions
// =========================================================================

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
        pid_state->D = config->kD * (-(*deriv_ptr));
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

    pid_state->I += config->tau * output_error * config->kI * dt;

    // Save state history
    pid_state->prevError  = error;
    pid_state->prevDeriv  = pid_state->D;
    pid_state->prevOutput = clipped_output;

    return clipped_output;
}

// static void update_all_controllers(
//     const PID_configs* configs,
//     const PID_params* params,
//     PID_context* ctx
// ) {
//     if (!configs || !params || !ctx) return;
//     if (!params->state_ref || !params->state_est || !params->lpf_data || !params->output) return;

//     double dt = params->dt;
//     if (dt <= 1e-6) return;

//     // Position error along vertical axis
//     double xe = params->state_ref->px - params->state_est->px;

//     // Convert into rotation matrix
//     double quat[4] = {
//         params->state_est->qw,
//         params->state_est->qx,
//         params->state_est->qy,
//         params->state_est->qz
//     };
//     double quat_Q_mat[9];
//     quaternion_Q(quat, quat_Q_mat);

//     // Thrust direction in world frame
//     double e1[3] = {1.0, 0.0, 0.0};
//     double thrust_dir_world[3];
//     mul(quat_Q_mat, e1, 0, thrust_dir_world, 3, 3, 1);

//     double vertical_efficiency = thrust_dir_world[0];
//     if (vertical_efficiency < 0.5) vertical_efficiency = 0.5;
//     if (vertical_efficiency > 1.0) vertical_efficiency = 1.0;

//     // Altitude PID
//     double thrust = pid_update(
//         &ctx->alt_pid_state,
//         &configs->alt_config,
//         xe,
//         PID_DERIV_CALCULATED,
//         NULL,
//         vertical_efficiency,
//         dt
//     );

//     // Lateral position control
//     double ye = params->state_ref->py - params->state_est->py;
//     double ze = params->state_ref->pz - params->state_est->pz;

//     double theta_z =  pid_update(&ctx->y_pos_pid_state, &configs->y_pos_config, ye, PID_DERIV_CALCULATED, NULL, 1.0, dt);
//     double theta_y = -pid_update(&ctx->z_pos_pid_state, &configs->z_pos_config, ze, PID_DERIV_CALCULATED, NULL, 1.0, dt);

//     // Desired quaternion construction
//     double q_des[4] = {1.0, 0.0, theta_y / 2.0, theta_z / 2.0};
//     double norm_q_des = sqrt(q_des[0]*q_des[0] + q_des[1]*q_des[1] + q_des[2]*q_des[2] + q_des[3]*q_des[3]);
//     if (norm_q_des > 0.0) {
//         q_des[0] /= norm_q_des; q_des[1] /= norm_q_des;
//         q_des[2] /= norm_q_des; q_des[3] /= norm_q_des;
//     }

//     // Attitude error quaternion
//     double q_est[4] = {params->state_est->qw, params->state_est->qx, params->state_est->qy, params->state_est->qz};
//     double q_est_R_trans[16];
//     quaternion_R(q_est, q_est_R_trans);
//     tran(q_est_R_trans, 4, 4);

//     double q_error[4];
//     mul(q_est_R_trans, q_des, 0, q_error, 4, 4, 1);

//     if (q_error[0] < 0.0) {
//         q_error[0] = -q_error[0]; q_error[1] = -q_error[1];
//         q_error[2] = -q_error[2]; q_error[3] = -q_error[3];
//     }

//     double v1_error = 2.0 * q_error[1];
//     double v2_error = 2.0 * q_error[2];
//     double v3_error = 2.0 * q_error[3];

//     // Gyro rate sensor pointers
//     const double* gyro_x_ptr = &params->lpf_data->gyro_lpf_rad_s[0];
//     const double* gyro_y_ptr = &params->lpf_data->gyro_lpf_rad_s[1];
//     const double* gyro_z_ptr = &params->lpf_data->gyro_lpf_rad_s[2];

//     double min_thrust_floor = 0.05;
//     double effective_thrust = (thrust < min_thrust_floor) ? min_thrust_floor : thrust;

//     double tilt_scale_y = effective_thrust * configs->y_tilt_config.tilt_L;
//     double tilt_scale_z = effective_thrust * configs->z_tilt_config.tilt_L;

//     // Gimbal / Torque PID updates
//     double beta_y_rad = pid_update(&ctx->y_tilt_state, &configs->y_tilt_config, v2_error, PID_DERIV_EXTERNAL_PTR, gyro_y_ptr, tilt_scale_y, dt);
//     double beta_z_rad = pid_update(&ctx->z_tilt_state, &configs->z_tilt_config, v3_error, PID_DERIV_EXTERNAL_PTR, gyro_z_ptr, tilt_scale_z, dt);
//     double moment     = pid_update(&ctx->roll_state,   &configs->roll_config,   v1_error, PID_DERIV_EXTERNAL_PTR, gyro_x_ptr, 1.0, dt);

//     // Hardware output dispatch
//     compute_control_output(&configs->chars, params->output, beta_y_rad, beta_z_rad, thrust, moment);
// }

// =========================================================================
// Algorithm Framework Interface
// =========================================================================

void generic_pid_update_init(Algorithm* alg, PID_config* config, PID_state* state) {
    if (!alg) return;

    alg->start = generic_pid_update_start;
    alg->loop = generic_pid_update_loop;
    alg->stop = generic_pid_update_stop;
    alg->context = state;  //state is our dynamic memory
    alg->configs = config;
    alg->params = NULL;
    alg->thread_idx = 1;
}

void generic_pid_update_start(Algorithm *self, PlatformRuntime *runtime) {
    (void)runtime;
    if (!self || !self->context) return;
    printf("PID start...\r\n");

    PID_state *state = (PID_state*)self->context;
    memset(state, 0, sizeof(PID_state));
}

void generic_pid_update_loop(Algorithm *self, PlatformRuntime *runtime) {
    (void)runtime;
    printf("PID Looping...\r\n");

    if (!self || !self->configs || !self->context) return;

    const PID_config *config = (const PID_config*)self->configs;
    // const PID_params  *params  = (const PID_params*)self->params;
    PID_state *state     = (PID_state*)self->context;

    // update_all_controllers(configs, params, ctx);
}

void generic_pid_update_stop(Algorithm *self, PlatformRuntime *runtime) {
    (void)runtime;
    if (!self || !self->context) return;

    PID_state *state = (PID_state*)self->context;
    memset(state, 0, sizeof(PID_state));
}
