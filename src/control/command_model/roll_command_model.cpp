#include "control/command_model/roll_command_model.h"
#include "math/math_constants.h"
#include "parameters/control_parameters.h"
#include <cmath>

using namespace ControlParameters;

TrackingDifferentiator::Reference RollCommandModel::angleReference(float target, float dt) {
  // phi 经 ±π 时跟踪最近的等价指令，避免 TD 走长弧。
  const float x = angle.value();
  // h 只影响指令整形，积分仍用实测 dt。
  return angle.step(x + remainderf(target - x, 2.0f * PI), ibs_roll_angle_jerk, dt, ibs_roll_angle_h_s);
}

TrackingDifferentiator::Reference RollCommandModel::rateReference(float target, float dt) {
  return rate.step(target, ibs_roll_rate_jerk, dt, ibs_roll_rate_h_s);
}
