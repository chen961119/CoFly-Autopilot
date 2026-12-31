#include "mixer/aileron_actuator_model.h"
#include <cmath>

void AileronActuatorModel::update(uint32_t nowUs, float dt, float (&position)[3], const float (&command)[3]) {
  using namespace ControlParameters;
  const auto delayUs = static_cast<uint32_t>(ibs_roll_servo_delay_ms * 1000.0f + 0.5f);
  auto &sample = history[next];
  sample.us = nowUs;
  for (int j = 0; j < 3; ++j) sample.cmd[j] = command[j];
  next = (next + 1) % capacity;
  if (used < capacity) ++used;

  // 按真实时间戳零阶保持，保留整段历史以支持在线增加延迟。零延迟直接使用本拍。
  const Sample *delayed = nullptr;
  for (unsigned age = 1; age <= used; ++age) {
    const auto &candidate = history[(next + capacity - age) % capacity];
    if (nowUs - candidate.us >= delayUs) {
      delayed = &candidate;
      break;
    }
  }
  const float tau = ibs_roll_servo_tau_ms / 1000.0f;
  const float gain = tau > 0.0f ? 1.0f - expf(-dt / tau) : 1.0f;
  for (int j = 0; j < 3; ++j) {
    const float target = delayed ? delayed->cmd[j] : 0.0f;
    position[j] += gain * (target - position[j]);
  }
}
