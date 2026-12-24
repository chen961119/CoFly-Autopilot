#pragma once

namespace tony {
// Offset in radians from trim. One independent history per control surface.
// Use the elevator INDI estimator's discrete dynamics for all three surfaces.
struct SurfaceServo {
    static constexpr int stepMs = 2;
    static constexpr int delayMs = 30;
    static constexpr int tauMs = 15;
    static_assert(delayMs % stepMs == 0, "Servo delay must be a whole number of steps");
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
