#pragma once
#include "math/low_pass.h"

inline float controlDerivative(float value, float previous, float dt, bool first) {
  return !first && validControlInterval(dt) ? (value - previous) / dt : 0.0f;
}

// 首拍仅建立差分起点，首个有效斜率初始化低通。可在滤波前对斜率限幅。
class FilteredDerivative {
public:
  float update(float value, float dt, float cutoffHz, bool first, float limit = 0.0f) {
    const bool valid = !first && validControlInterval(dt);
    if (valid) {
      float slope = (value - previous) / dt;
      if (limit > 0.0f) slope = constrain(slope, -limit, limit);
      filtered = filterControlValue(slope, filtered, cutoffHz, dt, !haveSlope);
    }
    previous = value;
    haveSlope = valid;
    return valid ? filtered : 0.0f;
  }

private:
  float previous = 0, filtered = 0;
  bool haveSlope = false;
};
