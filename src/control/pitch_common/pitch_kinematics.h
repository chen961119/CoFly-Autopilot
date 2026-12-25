#pragma once
#include "control/control_sample.h"
#include <Arduino.h>
#include <cmath>

// theta_dot = q*cos(phi) - r*sin(phi)。两种俯仰控制器共用换算，
// |phi| 超过 60° 时按分母 0.5 近似，避免 90° 附近除零和符号翻转。
inline float pitchBodyRateTarget(float thetaDot, const ImuFeedback &imu, float limit) {
  const float roll = imu.att[0];
  const float cosRoll = cos(roll);
  const float denominator = constrain(cosRoll, 0.5f, 1.0f);
  const float q = (thetaDot + sin(roll) * imu.ang_vel_filtered[2]) / denominator;
  return constrain(q, -limit, limit);
}
