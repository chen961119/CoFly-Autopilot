#include "control/yaw_rate_pid/yaw_rate_pid_controller.h"
#include "control/control_filters.h"
#include "math/units.h"
#include "parameters/control_parameters.h"
using namespace ControlParameters;

void YawRatePidController::update(const ControlTargets &targets, const ImuFeedback &imu, bool restart,
                                  YawRateControlOutput &out) {
  const bool first = restart || !initialized;
  const float coordinatedRate = Units::acceleration(1.0f) / V_cruise * tan(targets.roll) * cos(targets.pitch);
  out.rateTarget = targets.yawRate + coordinatedRate;
  const float error = out.rateTarget - imu.ang_vel_filtered[2];

  // 偏航限幅作用于已乘 Ki 的输出，保留在线修改 Ki 时的原有尺度。
  if (first || Ki_yaw_rate == 0.0f) {
    if (integral != 0.0f) integral = 0.0f;
  } else {
    const float next = integral + Ki_yaw_rate * error * imu.dt;
    integral = constrain(next, -i_limit_yaw_rate, i_limit_yaw_rate);
  }
  out.integralTerm = integral;
  out.proportionalTerm = Kp_yaw_rate * error;
  out.derivativeTerm = Kd_yaw_rate * controlDerivative(error, previousError, imu.dt, first);
  out.feedforwardTerm = Kff_yaw_rate * out.rateTarget;
  out.pidOutput = out.feedforwardTerm + out.proportionalTerm + out.integralTerm + out.derivativeTerm;
  previousError = error;
  initialized = true;
}
