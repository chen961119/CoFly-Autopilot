#pragma once
#include "control/control_sample.h"

#include "control/control_types.h"
#include "control/roll_common/roll_feedback.h"
#include "control/roll_common/roll_pid.h"

class SegmentedRollController {
public:
  void update(const float (&rollTargets)[CONTROL_AIRCRAFT_SLOTS], bool enabled,
              bool modeChanged,
              const RollFeedback &feedback, const ImuFeedback &imu,
              SegmentedRollControlOutput &out);

private:
  RollPid channels[CONTROL_AIRCRAFT_SLOTS];
  bool initialized = false;
};
