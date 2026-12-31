#pragma once
#include <stdint.h>
#include "parameters/control_parameters.h"

// 同向滚转分量的舵机估计。三路共用时间轴，历史只保存经过行程和速率限制的舵令。
class AileronActuatorModel {
public:
  void update(uint32_t nowUs, float dt, float (&position)[3], const float (&command)[3]);

private:
  struct Sample { uint32_t us; float cmd[3]; };
  // 0.5 ms 最小有效 dt，包含本拍和刚好落在最大延迟边界的一拍。
  static constexpr unsigned capacity = 2 * ControlParameters::ibs_roll_delay_max_ms + 1;
  Sample history[capacity]{};
  unsigned next = 0, used = 0;
};
