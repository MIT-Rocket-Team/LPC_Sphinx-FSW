#ifndef __QUATERNION_H__
#define __QUATERNION_H__

#include "declareFunctions.h"


void quaternion_H(double* H);

void quaternion_T(double* T);

void quaternion_hat(const double* w, double* W);

// L is 4x4
void quaternion_L(const double* q, double* L);

// R is 4x4
void quaternion_R(const double* q, double* R);


// Q is 3x3
void quaternion_Q(const double* q, double* Q);

// G is 4x3
void quaternion_G(const double* q, double* G); 


void quaternion_norm(double* q); 

void quaternion_expq(const double* phi, double* q);



#endif