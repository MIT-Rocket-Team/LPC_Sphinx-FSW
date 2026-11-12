#include "quaternion.h"

#include "declareFunctions.h"


void quaternion_H(double* H)
{
    // 4x3 row-major
    H[0] = 0; H[1] = 0; H[2] = 0;
    H[3] = 1; H[4] = 0; H[5] = 0;
    H[6] = 0; H[7] = 1; H[8] = 0;
    H[9] = 0; H[10]= 0; H[11]= 1;
}

void quaternion_T(double* T)
{
    // identity on scalar, -I on vector
    T[0] = 1;  T[1] = 0;  T[2] = 0;  T[3] = 0;

    T[4] = 0;  T[5] = -1; T[6] = 0;  T[7] = 0;
    T[8] = 0;  T[9] = 0;  T[10]= -1; T[11]= 0;
    T[12]= 0;  T[13]= 0; T[14]= 0;  T[15]= -1;
}


void quaternion_hat(const double* w, double* W)
{
    double wx = w[0], wy = w[1], wz = w[2];

    W[0] = 0;   W[1] = -wz; W[2] = wy;
    W[3] = wz;  W[4] = 0;   W[5] = -wx;
    W[6] = -wy; W[7] = wx;  W[8] = 0;
}

// L is 4x4
void quaternion_L(const double* q, double* L)
{
    double s = q[0];
    double x = q[1];
    double y = q[2];
    double z = q[3];

    L[0] = s;  L[1] = -x; L[2] = -y; L[3] = -z;

    L[4] = x;  L[5] = s;  L[6] = -z; L[7] = y;

    L[8] = y;  L[9] = z;  L[10]= s;  L[11]= -x;

    L[12]= z;  L[13]= -y; L[14]= x;  L[15]= s;
}

// R is 4x4
void quaternion_R(const double* q, double* R)
{
    double s = q[0];
    double x = q[1];
    double y = q[2];
    double z = q[3];

    R[0] = s;  R[1] = -x; R[2] = -y; R[3] = -z;

    R[4] = x;  R[5] = s;  R[6] = z;  R[7] = -y;

    R[8] = y;  R[9] = -z; R[10]= s;  R[11]= x;

    R[12]= z;  R[13]= y; R[14]= -x; R[15]= s;
}


// Q is 3x3
void quaternion_Q(const double* q, double* C)
{
    double L[16], R[16], RT[16], H[12], tmp1[12], tmp2[12];

    quaternion_L(q, L);
    quaternion_R(q, R);

    copy(R, RT, 4, 4);
    tran(RT, 4, 4);

    quaternion_H(H);

    // tmp1 = R^T * H   (4x4 * 4x3 -> 4x3)
    mul(RT, H, 0, tmp1, 4, 4, 3);

    // tmp2 = L * tmp1  (4x4 * 4x3 -> 4x3)
    mul(L, tmp1, 0, tmp2, 4, 4, 3);

    // C = H^T * tmp2   (3x4 * 4x3 -> 3x3)
    tran(H, 4, 3);
    mul(H, tmp2, 0, C, 3, 4, 3);
}

void quaternion_G(const double* q, double* G)
{
    double L[16], H[12];

    quaternion_L(q, L);
    quaternion_H(H);

    mul(L, H, 0, G, 4, 4, 3);
}

void quaternion_norm(double* q) {
    double t = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (!(t > 1e-12)) {
        // zero (or NaN) quaternion: fall back to identity instead of dividing by zero
        q[0] = 1.0; q[1] = 0.0; q[2] = 0.0; q[3] = 0.0;
        return;
    }
    q[0] /= t;
    q[1] /= t; 
    q[2] /= t; 
    q[3] /= t; 
}


void quaternion_expq(const double* phi, double* q)
{
    // Calculate |phi|
    double phi_mag = sqrt(phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2]);

    // Safeguard for very small rotations (prevents divide-by-zero)
    if (phi_mag < 1e-8) {
        // Small angle approximation
        q[0] = 1.0;
        q[1] = phi[0];
        q[2] = phi[1];
        q[3] = phi[2];
    } else {
        // expq calc: [cos(|phi|), phi / |phi| * sin(phi)]
        double sin_term = sin(phi_mag) / phi_mag;
        q[0] = cos(phi_mag);
        q[1] = phi[0] * sin_term;
        q[2] = phi[1] * sin_term;
        q[3] = phi[2] * sin_term;
    }

    // normalize more!
    quaternion_norm(q);
}