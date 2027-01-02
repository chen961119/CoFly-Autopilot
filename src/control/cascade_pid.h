#pragma once
#include "control/control_filters.h"
#include "control/error_integral.h"

// 俯仰 PID、等效滚转和每个分段各持有一个实例。外环先计算角度 PI，
// 调用方完成各轴的运动学换算和限幅，内环用同一拍的角速度目标。
class CascadePid {
public:
  struct RateGains {
    float kp, ki, kd, kff, integralLimit;
  };

  float anglePI(float error, float dt, float kp, float ki, float limit, bool restart) {
    if (restart) first = true;
    return kp * error + angleIntegral.update(error, dt, ki, limit, first);
  }

  void setRateTarget(float target, float weight, float limit) {
    rateTarget = first ? target : (1.0 - weight) * rateTarget + weight * target;
    // 在线调低限幅时，旧的滤波状态也必须落回新范围。
    rateTarget = constrain(rateTarget, -limit, limit);
  }

  bool firstSample() const { return first; }
  float target() const { return rateTarget; }

  float updateRate(float feedback, float dt, const RateGains &gains) {
    const float error = rateTarget - feedback;
    const float integral = rateIntegral.update(error, dt, gains.ki, gains.integralLimit, first);
    const float derivative = controlDerivative(error, previousError, dt, first);
    previousError = error;
    first = false;
    return gains.kff * rateTarget + gains.kp * error + integral + gains.kd * derivative;
  }

private:
  bool first = true;
  float rateTarget = 0, previousError = 0;
  ErrorIntegral angleIntegral, rateIntegral;
};
