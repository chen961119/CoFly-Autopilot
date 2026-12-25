#pragma once
#include "control/cascade_pid.h"
#include "control/control_sample.h"

class PitchPidController {
public:
  void updateAttitude(float pitchTarget, const ImuFeedback &imu, bool restart);
  void updateRate(const ImuFeedback &imu, PitchPidControlOutput &out);

private:
  CascadePid pid;
};
