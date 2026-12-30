#include "control/command_model/tracking_differentiator.h"
#include <cmath>

TrackingDifferentiator::Reference TrackingDifferentiator::step(float command, float r, float dt,
                                                              float filterTime) {
  const Reference out = state;
  const float h = filterTime > dt ? filterTime : dt;
  const float d = r * h * h;
  if (!(dt > 0 && d > 0)) return out;
  const float a0 = h * out.derivative;
  const float y = out.value - command + a0;
  // 在 |y|=d 和 |a|=d 处两侧表达式相等。
  const float a = a0 + (fabsf(y) <= d ? y :
      copysignf(0.5f * (sqrtf(d * (d + 8.0f * fabsf(y))) - d), y));
  const float fh = -r * (fabsf(a) <= d ? a / d : copysignf(1.0f, a));
  state.value += dt * out.derivative;
  state.derivative += dt * fh;
  return out;
}
