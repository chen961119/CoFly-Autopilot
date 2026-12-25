#pragma once
#include "control/control_sample.h"

// 仅由增稳任务调用，跟踪机体 Z 轴角速度。
class YawRatePidController {
public:
  void update(const ControlTargets &targets, const ImuFeedback &imu, bool restart,
              YawRateControlOutput &out);

private:
  bool initialized = false;
  float previousError = 0;
  float integral = 0;
};
