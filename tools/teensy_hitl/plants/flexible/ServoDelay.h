#pragma once
#include "../servo_dynamics.h"

namespace tony {
// Each actuator holds its own pre-simulation command for the first 10 ms.
struct ServoDelay {
    static constexpr int stepMs = COFLY_SERVO_STEP_MS;
    static constexpr int delayMs = 10;
    static_assert(delayMs % stepMs == 0, "Delay must be an integral number of steps");
    static constexpr int delaySteps = delayMs / stepMs;

    ServoDelay() = default;
    explicit ServoDelay(double initial) {
        for (double& value : history) value = initial;
    }

    double step(double command) {
        const double delayed = history[index];
        history[index] = command;
        index = (index + 1) % delaySteps;
        return delayed;
    }

private:
    double history[delaySteps]{};
    int index = 0;
};
} // namespace tony
