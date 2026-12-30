#pragma once
#include "control/command_model/roll_command_model.h"
#include "control/roll_ibs/roll_ibs_feedback.h"
#include "mixer/ibs_master_mixer.h"

class RollIbsController {
public:
  void update(const ControlSample &input, const RollFeedback &roll, bool restart,
              RollIbsControlOutput &out);

private:
  RollIbsFeedback feedback;
  RollCommandModel commands[2];
  IbsAllocator allocator;
  bool active = false;
};
