#pragma once
#include "control/control_types.h"

class ThrottleController {
public:
  // 油门杆 0～1；空速 m/s；控制周期取相邻空速样本的 dt（秒）。主机按增稳模式传入 enabled，不包含锁定判断。
  void update(float throttleTarget, float measuredAirspeed, bool feedbackValid,
              bool enabled, float dt);
  void resetIntegral() { integral = 0; }
  // 只在混控前选取最近的闭环结果或直通值。不会重复推进滤波或积分。
  ThrottleControlOutput select(float throttleTarget, bool valid, bool enabled);

private:
  ThrottleControlOutput output{};
  float filteredAirspeed = 0;
  float integral = 0; // 直接保存油门尺度的 I 项，限制为 ±0.3。
  bool filterInitialized = false;
};
