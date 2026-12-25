#pragma once
#include "control/control_sample.h"
class RollDampingController {
public:
  void update(const ImuFeedback &imu, RollDampingControlOutput &out) const;
};
