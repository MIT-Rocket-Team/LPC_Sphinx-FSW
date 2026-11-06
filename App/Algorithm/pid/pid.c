#include "pid.h"
#include "quaternion.h"
#include "declareFunctions.h"


PID_state make_pid_state(const PID_config config) {
    PID_state state;
    state.config = config; 
    state.P = 0; 
    state.I = 0; 
    state.D = 0; 
    state.prevDeriv = 0; 
    state.prevError = 0;
    state.prevOutput = 0;  

    return state; 
}


int init_controller_state(Controller_state* state, 
    const PID_config* alt_pid_config, 
    const PID_config* y_tilt_config, 
    const PID_config* z_tilt_config, 
    const PID_config* roll_config, 
    VehicleState* state_ref, VehicleState* state_est) {
    if (state_ref == NULL || state_est == NULL) return -1; 


    // ehhh pass by value here not optimal
    state->alt_pid_state = make_pid_state(*alt_pid_config); 
    state->y_tilt_state = make_pid_state(*y_tilt_config); 
    state->z_tilt_state = make_pid_state(*z_tilt_config); 
    state->roll_state = make_pid_state(*roll_config); 
    state->state_ref = state_ref; 
    state->state_est = state_est; 

    return 0; 
}


double update_pid_altitude(PID_state* pid_state, VehicleState* state_ref, VehicleState* state_est, double dt) {

    PID_config *config = &pid_state->config; 

    double error = state_ref->px - state_est->px; 
    pid_state->P = config->kP * error;
    pid_state->I += config->kI * error * dt;
    pid_state->D = (config->kD*(error-pid_state->prevError) + config->tau_d*pid_state->prevDeriv)/(config->tau_d+dt);

    double non_clipped_output = pid_state->P + pid_state->I + pid_state->D;
    

    double quat[4] = {state_est->qw, state_est->qx, state_est->qy, state_est->qz}; 

    double quat_Q_mat[3*3]; 
    quaternion_Q(quat, quat_Q_mat); 
    
    double arr2[3*1] = {1, 0, 0}; 

    double thrust_dir_world[3*1]; 
    mul(quat_Q_mat, arr2, 0, thrust_dir_world, 3, 3, 1); 

    double vertical_efficiency = thrust_dir_world[0]; 
    vertical_efficiency = min(max(vertical_efficiency, 0.5), 1.0); 


    double scaled_thrust = non_clipped_output / vertical_efficiency; //  scale thrust to not lose altitude when pitch/yawing

    // antiwindup
    double clipped_output; 

    if (scaled_thrust < config->output_min) {
        clipped_output = config->output_min;
        pid_state->I += config->tau * (clipped_output - non_clipped_output) * config->kI * dt; 
    } else if (scaled_thrust > config->output_max) {
        clipped_output = config->output_max;
        pid_state->I += config->tau * (clipped_output - non_clipped_output) * config->kI * dt; 
    } else {
        clipped_output = scaled_thrust; 
    }

    
    pid_state->prevError = error; 
    pid_state->prevDeriv = pid_state->D; 
    pid_state->prevOutput = clipped_output; 

    return clipped_output; 
}

double update_pid_tilt(PID_state* pid_state, double v_error, double thrust, double gyro_reading, VehicleState* state_ref, VehicleState* state_est, double dt) {

    PID_config *config = &pid_state->config; 

    pid_state->P = config->kP * v_error; 
    pid_state->I += config->kI * v_error * dt; 
    pid_state->D = config->kD * (-gyro_reading); 

    double tau_tilt_cmd = pid_state->P + pid_state->I + pid_state->D; 
    double non_clipped_output = tau_tilt_cmd / (thrust*config->tilt_L); 


    double clipped_output; 
    // antiwindup
    if (non_clipped_output > config->output_max) {
        clipped_output = config->output_max;
        pid_state->I += config->tau * (clipped_output - non_clipped_output) * config->kI * dt; 
    } else if (non_clipped_output < config->output_min) {
        clipped_output = config->output_min;
        pid_state->I += config->tau * (clipped_output - non_clipped_output) * config->kI * dt;
    } else {
        clipped_output = non_clipped_output;
    }

    pid_state->prevOutput = clipped_output;


    return clipped_output; 
}

double update_pid_roll(PID_state* pid_state, double v1_error, double gyro_x, VehicleState* state_ref, VehicleState* state_est, double dt) {
    
    PID_config *config = &pid_state->config; 

    pid_state->P = config->kP * v1_error; 
    pid_state->I += config->kI * v1_error * dt; 
    pid_state->D = config->kD * (-gyro_x); 

    double tau_roll_cmd = pid_state->P + pid_state->I + pid_state->D; 
    double non_clipped_output = tau_roll_cmd; 


    double clipped_output; 
    // antiwindup
    if (non_clipped_output > config->output_max) {
        clipped_output = config->output_max;
        pid_state->I += config->tau * (clipped_output - non_clipped_output) * config->kI * dt; 
    } else if (non_clipped_output < config->output_min) {
        clipped_output = config->output_min;
        pid_state->I += config->tau * (clipped_output - non_clipped_output) * config->kI * dt;
    } else {
        clipped_output = non_clipped_output;
    }

    pid_state->prevOutput = clipped_output;


    return clipped_output; 
}


void update_all_controllers(struct system_characteristics* chars, Controller_state* state, LPF_state* lpf_data, struct control_output* output, double dt) {
    double thrust = update_pid_altitude(&state->alt_pid_state, state->state_ref, state->state_est, dt); 

    double theta_y = 0; 
    double theta_z = 0; 

    double q_est[4] = {state->state_est->qw, state->state_est->qx, state->state_est->qy, state->state_est->qz};


    double q_des[4] = {1, 0, theta_y / 2, theta_z / 2}; 
    
    double q_est_right_trans[4*4]; 
    quaternion_R(q_est, q_est_right_trans); 
    tran(q_est_right_trans, 4, 4); 

    double q_error[4*1]; 
    mul(q_est_right_trans, q_des, 0, q_error, 4, 4, 1); 

    double v1_error = q_error[1] / 4; 
    double v2_error = q_error[2] / 4; 
    double v3_error = q_error[3] / 4;

    // double gyro_x = data->gyro_lsm[0]; 
    // double gyro_y = data->gyro_lsm[1];
    // double gyro_z = data->gyro_lsm[2]; 
    double gyro_x = lpf_data->gyro_lpf_rad_s[0]; 
    double gyro_y = lpf_data->gyro_lpf_rad_s[1]; 
    double gyro_z = lpf_data->gyro_lpf_rad_s[2]; 
    
    // output angles in radians
    double beta_y_rad = update_pid_tilt(&state->y_tilt_state, v2_error, thrust, gyro_y, state->state_ref, state->state_est, dt); 
    double beta_z_rad = update_pid_tilt(&state->z_tilt_state, v3_error, thrust, gyro_z, state->state_ref, state->state_est, dt); 

    double moment = update_pid_roll(&state->roll_state, v1_error, gyro_x, state->state_ref, state->state_est, dt); 
    
    output->thrust = thrust;
    output->moment = moment;
    output->beta_y_rad = beta_y_rad;
    output->beta_z_rad = beta_z_rad;
}