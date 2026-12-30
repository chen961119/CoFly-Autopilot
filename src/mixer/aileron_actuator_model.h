#pragma once
#include <stdint.h>

// 同向滚转分量的舵机估计。三路共用时间轴，历史只保存经过行程和速率限制的舵令。
class AileronActuatorModel {
public:
  void update(uint32_t nowUs, float dt, float (&position)[3], const float (&command)[3]);

private:
  struct Sample { uint32_t us; float cmd[3]; };
  static constexpr unsigned capacity = 22; // 10 ms，最小有效 dt 为 0.5 ms
  Sample history[capacity]{};
  unsigned first = 0, used = 0;
  float delayed[3]{};
};
