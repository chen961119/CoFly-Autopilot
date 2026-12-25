#pragma once
#include "control/control_sample.h"

#include "control/control_types.h"
#include "control/roll_common/roll_feedback.h"
#include "control/roll_common/roll_pid.h"

class SegmentedRollController {
public:
  void updateAttitude(const float (&rollTargets)[CONTROL_AIRCRAFT_SLOTS],
                      const RollFeedback &feedback, const ImuFeedback &imu, bool restart,
                      SegmentedRollControlOutput &out);
  void updateRate(const ImuFeedback &imu, SegmentedRollControlOutput &out);

private:
  void invalidate(SegmentedRollControlOutput &out);
  RollPid channels[CONTROL_AIRCRAFT_SLOTS];
  bool recoveryPending = false;
};
