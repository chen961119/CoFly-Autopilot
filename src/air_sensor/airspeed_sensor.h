#pragma once

#include <MS4525.h>

class AirspeedSensor final : public MS4525read_Task {
public:
  explicit AirspeedSensor(TwoWire &bus) : MS4525read_Task(bus) {}

  bool readFreshPressure(float &pressure);
  bool calibrateZero();
};
