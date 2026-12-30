#include "mixer/aileron_actuator_model.h"
#include <cmath>

void AileronActuatorModel::update(uint32_t nowUs, float dt, float (&position)[3], const float (&command)[3]) {
  while (used && nowUs - history[first].us >= 10000u) {
    for (int j = 0; j < 3; ++j) delayed[j] = history[first].cmd[j];
    first = (first + 1) % capacity;
    --used;
  }
  if (used < capacity) {
    Sample &s = history[(first + used++) % capacity];
    s.us = nowUs;
    for (int j = 0; j < 3; ++j) s.cmd[j] = command[j];
  }
  const float gain = 1.0f - expf(-dt / 0.015f);
  for (int j = 0; j < 3; ++j) position[j] += gain * (delayed[j] - position[j]);
}
