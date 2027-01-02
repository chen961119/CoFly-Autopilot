#pragma once
#include "control/control_types.h"
#include <stdint.h>

struct AirspeedSample;

class ThrottleController {
public:
  // 仅 AirspeedBasedControl 任务推进 PI。手动、开关或近零杆切换用版本号隔离。
  ThrottleControlOutput update(float throttleTarget, bool automatic, uint32_t epoch,
                               const AirspeedSample &sample);
  static bool idle(float stick) { return stick <= 0.02f; }
  static ThrottleControlOutput direct(float throttleTarget, bool automatic, float filteredAirspeed);

private:
  uint32_t lastEpoch = 0;
  float integral = 0;
  bool active = false;
};
