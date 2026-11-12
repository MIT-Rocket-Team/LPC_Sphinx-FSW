#include "kalman_utils.h"
#include "quaternion.h"
// computation helpers

void compute_TB(control_output* controller_output, double* TB_out) {
    // compute T_B, the thrust in the body frame
    double q_TVC[4] = {1.0, 0, controller_output->beta_y_rad / 2.0, controller_output->beta_z_rad / 2.0}; 
    quaternion_norm(q_TVC); 

    double C_TVC[3*3]; // rotation matrix for q_TVC
    quaternion_Q(q_TVC, C_TVC); 

    double T_P[3*1] = {controller_output->thrust, 0, 0}; // thrust in props frame

    double T_B[3*1]; 
    mul(C_TVC, T_P, 0, T_B, 3, 3, 1); // compute T_B by rotating T_P by C_TVC

    TB_out[0] = T_B[0]; 
    TB_out[1] = T_B[1]; 
    TB_out[2] = T_B[2]; 
}

void compute_A_known(const double* q_k, control_output* controller_output, double mass, double* A_known) {
    
    double Qq_k[3*3];  
    quaternion_Q(q_k, Qq_k);

    double T_B[3*1]; 
    compute_TB(controller_output, T_B); 

    // compute Q(q_k)T_B, the thrust in the inertial frame
    double T_inertial[3*1]; 
    mul(Qq_k, T_B, 0, T_inertial, 3, 3, 1); 

    A_known[0] = T_inertial[0] / mass; 
    A_known[1] = T_inertial[1] / mass; 
    A_known[2] = T_inertial[2] / mass; 
}

// Jacobian of Q(q)^T v (inertial -> body)
// with respect to the attitude error d, where q_true = q (x) [sqrt(1-|d|^2), d]:
//   H^T * [L^T(q)L(Hv) + R(q)R(Hv)T] * G(q)
// TODO: this can be simplified, if calculations are too expensive
void compute_attitude_jacobian(const double* q, const double* v, double* jacobian) 
{
    // 1. Create pure vector quaternion Hv (pad 0 at the scalar position)
    double Hv[4] = {0.0, v[0], v[1], v[2]};

    // 2. Prepare left and right multiply matrices
    double L_qk[16], L_qk_T[16], L_Hv[16];
    quaternion_L(q, L_qk);
    copy(L_qk, L_qk_T, 4, 4);
    tran(L_qk_T, 4, 4);          // L^T(q)
    quaternion_L(Hv, L_Hv);      // L(H * v)

    double R_qk[16], R_Hv[16], T_mat[16];
    quaternion_R(q, R_qk);       // R(q)
    quaternion_R(Hv, R_Hv);      // R(H * v)
    quaternion_T(T_mat);         // Conjugate matrix T

    // 3. term1 = L^T(q) * L(H * v)
    double term1[16];
    mul(L_qk_T, L_Hv, FALSE, term1, 4, 4, 4);

    // 4. term2 = R(q) * R(H * v) * T
    double tmp_R_T[16], term2[16];
    mul(R_Hv, T_mat, FALSE, tmp_R_T, 4, 4, 4);
    mul(R_qk, tmp_R_T, FALSE, term2, 4, 4, 4);

    // 5. sum_terms = term1 + term2
    double sum_terms[16];
    for (int i = 0; i < 16; ++i) { 
        sum_terms[i] = term1[i] + term2[i];
    }

    // 6. Multiply by H^T on the left
    double H_mat[12], H_mat_T[12];
    quaternion_H(H_mat);
    copy(H_mat, H_mat_T, 4, 3);
    tran(H_mat_T, 4, 3); // Now 3x4

    double tmp_H_sum[12]; // 3x4 * 4x4 -> 3x4
    mul(H_mat_T, sum_terms, FALSE, tmp_H_sum, 3, 4, 4);

    // 7. Multiply by G(q) on the right
    double G_qk[12]; // 4x3
    quaternion_G(q, G_qk);

    // Final result is 3x3
    mul(tmp_H_sum, G_qk, FALSE, jacobian, 3, 4, 3);
}

// Jacobian of Q(q) v (body -> inertial)
// with respect to the attitude error d, where q_true = q (x) [sqrt(1-|d|^2), d]:
//   H^T * [R^T(q)R(Hv) + L(q)L(Hv)T] * G(q)
// TODO: this can be simplified, if calculations are too expensive
void compute_rotation_jacobian(const double* q, const double* v, double* jacobian)
{
    // 1. Pure vector quaternion Hv
    double Hv[4] = {0.0, v[0], v[1], v[2]};

    // 2. Left and right multiply matrices
    double L_qk[16], L_Hv[16];
    quaternion_L(q, L_qk);       // L(q)
    quaternion_L(Hv, L_Hv);      // L(H * v)

    double R_qk[16], R_qk_T[16], R_Hv[16], T_mat[16];
    quaternion_R(q, R_qk);
    copy(R_qk, R_qk_T, 4, 4);
    tran(R_qk_T, 4, 4);          // R^T(q)
    quaternion_R(Hv, R_Hv);      // R(H * v)
    quaternion_T(T_mat);         // Conjugate matrix T

    // 3. term1 = R^T(q) * R(H * v)
    double term1[16];
    mul(R_qk_T, R_Hv, FALSE, term1, 4, 4, 4);

    // 4. term2 = L(q) * L(H * v) * T
    double tmp_L_T[16], term2[16];
    mul(L_Hv, T_mat, FALSE, tmp_L_T, 4, 4, 4);
    mul(L_qk, tmp_L_T, FALSE, term2, 4, 4, 4);

    // 5. sum_terms = term1 + term2
    double sum_terms[16];
    for (int i = 0; i < 16; ++i) {
        sum_terms[i] = term1[i] + term2[i];
    }

    // 6. Multiply by H^T on the left
    double H_mat[12], H_mat_T[12];
    quaternion_H(H_mat);
    copy(H_mat, H_mat_T, 4, 3);
    tran(H_mat_T, 4, 3); // Now 3x4

    double tmp_H_sum[12]; // 3x4 * 4x4 -> 3x4
    mul(H_mat_T, sum_terms, FALSE, tmp_H_sum, 3, 4, 4);

    // 7. Multiply by G(q) on the right
    double G_qk[12]; // 4x3
    quaternion_G(q, G_qk);

    // Final result is 3x3
    mul(tmp_H_sum, G_qk, FALSE, jacobian, 3, 4, 3);
}


void compute_A_matrix(const double* q_k, const double* q_k_new, const double* dq_k, 
                      const double* T_B, double dt, double mass, double* A) 
{
    // 1. Initialize A as 9x9 zeros
    zeros(A, 9, 9);

    // 2. Set the simple linear blocks (dp/dp, dp/dv, dv/dv)
    for (int i = 0; i < 3; ++i) {
        A[(i + 0) * 9 + (i + 0)] = 1.0; // dp_k+1 / dp_k = I
        A[(i + 0) * 9 + (i + 3)] = dt;  // dp_k+1 / dv_k = I * dt
        A[(i + 3) * 9 + (i + 3)] = 1.0; // dv_k+1 / dv_k = I
    }

    // ====================================================================
    // 3. Compute Block (1,2): dv_k+1 / dq_k  (Equation 60)
    // ====================================================================
    
    // v_k+1 depends on Q(q_k) T^B (body -> inertial), so this needs the Jacobian of
    // Q(q) v, not Q(q)^T v: compute_attitude_jacobian() would be wrong here.
    double dv_dq[9];
    compute_rotation_jacobian(q_k, T_B, dv_dq);

    // Scale by dt / m
    scale(dv_dq, dt / mass, 3, 3);

    // Insert dv_dq into A at rows 3-5, cols 6-8
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            A[(r + 3) * 9 + (c + 6)] = dv_dq[r * 3 + c];
        }
    }

    // ====================================================================
    // 4. Compute Block (2,2): dq_k+1 / dq_k (Equation 61)
    // ====================================================================

    double G_qnext[12], G_qnext_T[12];
    quaternion_G(q_k_new, G_qnext); // G(q_k+1)
    copy(G_qnext, G_qnext_T, 4, 3);
    tran(G_qnext_T, 4, 3);          // G(q_k+1)^T is 3x4

    double R_dq[16];
    quaternion_R(dq_k, R_dq);       // R(delta_q_k)

    // G(q_k+1)^T * R(delta_q_k)
    double tmp_Gnext_R[12]; // 3x4 * 4x4 -> 3x4
    mul(G_qnext_T, R_dq, FALSE, tmp_Gnext_R, 3, 4, 4);

    // Multiply by G(q_k) on the right
    double G_qk[12];
    quaternion_G(q_k, G_qk);
    
    double dq_dq[9]; // 3x4 * 4x3 -> 3x3
    mul(tmp_Gnext_R, G_qk, FALSE, dq_dq, 3, 4, 3);

    // Insert dq_dq into A at rows 6-8, cols 6-8
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            A[(r + 6) * 9 + (c + 6)] = dq_dq[r * 3 + c];
        }
    }
}