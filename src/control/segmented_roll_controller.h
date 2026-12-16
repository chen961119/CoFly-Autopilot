#pragma once

#include "control/control_types.h"
#include "control/roll_feedback.h"
#include "control/roll_pid.h"

class SegmentedRollController {
public:
  void update(const float (&rollTargets)[CONTROL_AIRCRAFT_SLOTS], bool enabled,
              bool integralEnabled, bool modeChanged,
              const RollFeedback &feedback);

private:
  RollPid channels[CONTROL_AIRCRAFT_SLOTS];
  bool initialized = false;
};
