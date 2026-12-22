#pragma once

namespace tony {
// Elevator offsets in radians. Match flexible's INDI estimator at 500 Hz.
// Each loop owns one neutral-initialized history per aircraft.
struct ElevatorServo {
    static constexpr int stepMs = 2;
    static constexpr int delayMs = 30;
    static constexpr int tauMs = 15;
    static_assert(delayMs % stepMs == 0, "Elevator delay must be a whole number of steps");
    static constexpr int delaySteps = delayMs / stepMs;
    double history[delaySteps]{};
    int index = 0;
    double angle = 0;

    double step(double target) {
        const double delayed = history[index];
        history[index] = target;
        index = (index + 1) % delaySteps;
        // INDI uses backward Euler, with the delayed target held for this step.
        constexpr double gain = double(stepMs) / (tauMs + stepMs);
        angle += gain * (delayed - angle);
        return angle;
    }
};
} // namespace tony
