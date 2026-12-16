#pragma once

#include "control/roll_pid_controller.h"

class SegmentedRollController {
public:
  void update(const ControlTargets &targets, bool enabled, bool integralEnabled, bool modeChanged);

private:
  RollPidController channels[CONTROL_AIRCRAFT_SLOTS];
  bool initialized = false;
};
