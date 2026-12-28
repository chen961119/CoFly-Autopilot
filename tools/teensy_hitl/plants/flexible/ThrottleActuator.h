#pragma once
#include "ServoDelay.h"
#include <algorithm>
#include <cmath>

namespace tony {
// The case stores the DFP1070 forward thrust envelope at 10 m/s in newtons.
// Trim seeds the initial state and delay history only.
class ThrottleActuator {
public:
    static constexpr int tauMs = 15;

    ThrottleActuator(double trimThrust, double maxThrust)
        : delay(trimThrust), thrust(trimThrust), limit(maxThrust) {}

    double step(double throttle) {
        const double target = std::clamp(throttle, 0.0, 1.0) * limit;
        const double gain = 1.0 - std::exp(-double(ServoDelay::stepMs) / tauMs);
        thrust += gain * (delay.step(target) - thrust);
        return thrust;
    }

private:
    ServoDelay delay;
    double thrust;
    double limit;
};
} // namespace tony
