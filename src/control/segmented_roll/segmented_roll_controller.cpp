#include "control/segmented_roll/segmented_roll_controller.h"

#include "config/aircraft_config.h"
#include "control/control_output.h"
#include "math/math_constants.h"
#include "system/flight_clock.h"
#include <cmath>

namespace {
float wrapAngle(float x) {
  return remainderf(x, 2.0f * PI);
}

} // namespace

void SegmentedRollController::update(const float (&rollTargets)[CONTROL_AIRCRAFT_SLOTS],
                                     bool enabled, bool modeChanged,
                                     const RollFeedback &feedback, const ImuFeedback &imu,
              SegmentedRollControlOutput &out) {
  const float dt = imu.dt;
  out = {};
  out.selected = enabled && !aircraftIsSingle();
  const bool reset = !initialized;
  initialized = false;
  if (!out.selected) return;

  // 过期或无效数据不沿用上一拍的输出和历史，也不回退到同样依赖该数据的整机 PID。
  if (!feedback.valid || !finiteRollValue(dt) || dt < 1.0e-5f || dt > 0.1f) return;
  for (int s = 0; s < aircraftCount() - 1; ++s)
    if (!finiteRollValue(rollTargets[s])) return;

  for (int child = 1; child < aircraftCount(); ++child) {
    const int parent = rollSegmentParent(child), s = child - 1;
    out.angleTarget[s] = rollTargets[s];
    const float phi = feedback.angle[parent];
    out.angleMean[s] = wrapAngle(phi + 0.5f * wrapAngle(feedback.angle[child] - phi));
    out.rateMean[s] = 0.5f * (feedback.rate[parent] + feedback.rate[child]);

    auto &pid = channels[s];
    pid.prepare(modeChanged, reset);
    const auto result = pid.updateMeasured(out.angleTarget[s], out.angleMean[s], out.rateMean[s],
                                           true, dt, imu.rollIntegralDt);
    if (!finiteRollValue(result.pidOutput)) {
      out = {};
      out.selected = true;
      return;
    }
    out.rateTarget[s] = result.rateTarget;
    out.pidOutputs[s] = result.pidOutput;
  }
  out.valid = true;
  initialized = true;
}
