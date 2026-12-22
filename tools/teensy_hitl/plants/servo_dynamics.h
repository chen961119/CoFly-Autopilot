#pragma once
#include <math.h>

/* One angle offset per surface. Hold the current target over [k,k+1)
   and integrate the first-order response exactly, with no transport delay. */
enum { COFLY_SERVO_STEP_MS=2, COFLY_SERVO_TAU_MS=20 };

static inline void cofly_servo_step(double *state, const double *target, int channels) {
    const double gain = 1. - exp(-(double)COFLY_SERVO_STEP_MS / COFLY_SERVO_TAU_MS);
    for (int i=0; i<channels; ++i)
        state[i] += gain * (target[i] - state[i]);
}
