#include "control/command_model/roll_command_model.h"
#include "math/math_constants.h"
#include <cmath>

TrackingDifferentiator::Reference RollCommandModel::angleReference(float target, float dt) {
  // phi 经 ±π 时跟踪最近的等价指令，避免 TD 走长弧。
  const float x = angle.value();
  // 三机柔性 SIL 对齐等效 PID。预测步长用于整形，积分仍按实测 dt。
  constexpr float maxAcceleration = 6.0f;  // rad/s²
  constexpr float filterTime = 0.14f;     // s
  return angle.step(x + remainderf(target - x, 2.0f * PI), maxAcceleration, dt, filterTime);
}

TrackingDifferentiator::Reference RollCommandModel::rateReference(float target, float dt) {
  constexpr float maxJerk = 130.0f;  // rad/s³
  return rate.step(target, maxJerk, dt);
}
