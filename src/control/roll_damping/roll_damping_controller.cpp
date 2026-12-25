#include "control/roll_damping/roll_damping_controller.h"
#include "parameters/control_parameters.h"
using namespace ControlParameters;

void RollDampingController::update(const ImuFeedback &imu, RollDampingControlOutput &out) const {
  out.rateTarget = 0.0f;
  out.dampingCommand = - k_Clp * imu.ang_vel_filtered[0];
}
