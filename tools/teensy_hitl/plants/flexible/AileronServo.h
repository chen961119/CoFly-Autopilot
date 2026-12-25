#pragma once
#include "ServoDelay.h"
#include <cmath>

namespace tony {
// Exact zero-order-hold response to the delayed target, relative to trim.
struct AileronServo {
    static constexpr int tauMs = 15;
    ServoDelay delay;
    double angle = 0;

    double step(double target) {
        const double gain = 1.0 - std::exp(-double(ServoDelay::stepMs) / tauMs);
        angle += gain * (delay.step(target) - angle);
        return angle;
    }
};
} // namespace tony
