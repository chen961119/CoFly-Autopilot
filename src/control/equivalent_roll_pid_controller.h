#pragma once
#include "control/roll_feedback.h"
#include "control/roll_pid.h"

class EquivalentRollPidController {
public:
  void prepare(bool integralEnabled, bool modeChanged, bool rollChanged) {
    pid.prepare(integralEnabled, modeChanged, rollChanged);
  }
  void update(float rollTarget, bool enabled, const RollFeedback &feedback);

private:
  RollPid pid;
};
