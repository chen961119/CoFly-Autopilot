#include "control/roll_common/roll_pid.h"
#include "math/units.h"
#include "parameters/control_parameters.h"

using namespace ControlParameters;

void RollPid::updateAttitude(float rollTarget, float angle, float dt, bool restart) {
  const float rate = pid.anglePI(rollTarget - angle, dt, Kp_roll_angle, Ki_roll_angle,
                                 i_limit_roll_angle, restart);
  const float limit = Units::toRadians(roll_pid_rate_limit_dps);
  pid.setRateTarget(constrain(rate, -limit, limit), B_loop_roll, limit);
}

RollPid::Result RollPid::updateRate(float rate, float dt) {
  const bool first = pid.firstSample();
  const float output = pid.updateRate(rate, dt, {Kp_roll_rate, Ki_roll_rate, Kd_roll_rate,
                                                 Kff_roll_rate, i_limit_roll_rate});
  filteredOutput = filterControlValue(output, filteredOutput, roll_pid_lpf_fc, dt, first);
  const float derivative = outputDerivative.update(output, dt, roll_pid_dot_lpf_fc, first);
  return {output, filteredOutput, derivative, pid.target()};
}
