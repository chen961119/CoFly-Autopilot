#pragma once
#include <math.h>

/* Positive surface command means down. Channel direction is corrected only here.
   Two-point channels use 0..1, with physical neutral at 0.5 for a surface. */
static inline double cofly_pwm_command(double pwm, int reverse, double lo, double trim,
                                       double hi, int two_point, int throttle) {
    double command;
    if (two_point) {
        if (hi <= lo) return 0.;
        const double u = (reverse ? hi - pwm : pwm - lo) / (hi - lo);
        command = throttle ? u : 2.*u - 1.;
    } else {
        const double span = pwm >= trim ? hi - trim : trim - lo;
        command = span > 0. ? (reverse ? trim - pwm : pwm - trim) / span : 0.;
    }
    return fmin(1., fmax(throttle ? 0. : -1., command));
}

/* Planar vectors: left[0:n], right[0:n], elevator[0:n], throttle[0:n].
   travel = positive magnitudes [aileron up, down, elevator up, down] in degrees. */
static inline void cofly_surface_angles(const double *command, unsigned n,
                                        const double *travel, double *output) {
    const double rad = 3.14159265358979323846 / 180.;
    for (unsigned i = 0; i < 3*n; ++i) {
        const double u = fmin(1., fmax(-1., command[i]));
        const unsigned pair = i < 2*n ? 0 : 2;
        output[i] = u * travel[pair + (u >= 0.)] * rad;
    }
    for (unsigned i = 3*n; i < 4*n; ++i) output[i] = fmin(1., fmax(0., command[i]));
}
