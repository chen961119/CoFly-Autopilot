#pragma once
#include "ServoDelay.h"

namespace tony {
// Backward Euler, matching the elevator model used by INDI.
struct ElevatorServo {
    static constexpr int tauMs = 15;
    ServoDelay delay;
    double angle = 0;

    double step(double target) {
        constexpr double gain = double(ServoDelay::stepMs) / (tauMs + ServoDelay::stepMs);
        angle += gain * (delay.step(target) - angle);
        return angle;
    }
};
} // namespace tony
