#pragma once

// Roll, pitch and configuration limit the error integral before applying Ki.
// Clearing only this state leaves the other loop and the P/D/FF paths intact.
class ErrorIntegral {
public:
  float update(float error, float dt, float ki, float limit) {
    if (ki == 0.0f) {
      reset();
      return 0.0f;
    }
    const float next = sum + error * dt;
    sum = next < -limit ? -limit : (next > limit ? limit : next);
    return ki * sum;
  }
  void reset() { sum = 0.0f; }

private:
  float sum = 0.0f;
};
