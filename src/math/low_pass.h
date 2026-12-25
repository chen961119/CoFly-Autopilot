#pragma once
#include "math/math_constants.h"

inline bool validControlInterval(float dt) { return dt > 1.e-6f; }

// 传感器和控制器共用的一阶低通。首个有效值直接通过，调用方只保存最终输出。
inline float filterControlValue(float input, float previous, float cutoffHz, float dt, bool first) {
  if (first || cutoffHz <= 0.0f || !validControlInterval(dt)) return input;
  const float tau = 1.0f / (2 * PI * cutoffHz);
  return previous + dt / (tau + dt) * (input - previous);
}
