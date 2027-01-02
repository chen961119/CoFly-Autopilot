#include "control/roll_ibs/roll_ibs_controller.h"
#include "math/math_constants.h"
#include "parameters/control_parameters.h"
#include <cmath>

void RollIbsController::update(const ControlSample &input, const RollFeedback &roll, bool restart,
                               RollIbsControlOutput &out) {
  out = {};
  out.selected = true;
  const bool first = restart || !active;
  active = false;
  if (!feedback.read(input, roll, first, out)) return;
  if (first) allocator = {};
  const float dt = input.imu.dt;
  // TonyFlight/attitude_control/phi_ctl：g=I，dh/du=I，滑模项关闭。
  const float k1 = ControlParameters::ibs_roll_k1;
  const float k2 = ControlParameters::ibs_roll_k2;
  for (int i = 0; i < 2; ++i) {
    auto &model = commands[i];
    if (first) model.reset(out.angleMean[i], out.rateMean[i]);
    const auto phi = model.angleReference(input.intent.targets.segmentedRoll[i], dt);
    const float z1 = remainderf(out.angleMean[i] - phi.value, 2.0f * PI);
    const float pCommand = phi.derivative - k1 * z1 - feedback.coupling[i];
    const auto p = model.rateReference(pCommand, dt);
    const float z2 = out.rateMean[i] - p.value;
    out.angleRef[i] = phi.value;
    out.rateRef[i] = p.value;
    out.accelerationRef[i] = p.derivative - z1 - k2 * z2;
    out.increment[i] = out.accelerationRef[i] - out.acceleration[i];
    if (!finiteRollValue(out.increment[i])) return;
  }
  allocator.update(input, out);
  active = out.valid = true;
}
