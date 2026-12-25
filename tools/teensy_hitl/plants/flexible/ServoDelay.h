#pragma once
#include "../servo_dynamics.h"

namespace tony {
// Independent FIFO for each flexible surface. Inputs are offsets from trim.
struct ServoDelay {
    static constexpr int stepMs = COFLY_SERVO_STEP_MS;
    static constexpr int delayMs = 10;
    static_assert(delayMs % stepMs == 0, "Delay must be an integral number of steps");
    static constexpr int delaySteps = delayMs / stepMs;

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
