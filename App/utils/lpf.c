#include "lpf.h"

double lpf(double prev, double sample, double alpha) {
    return alpha * sample + (1.0 - alpha) * prev;
}