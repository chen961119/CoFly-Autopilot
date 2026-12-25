#include "control/segmented_roll/segmented_roll_controller.h"

#include "config/aircraft_config.h"
#include "math/math_constants.h"
#include <cmath>

namespace {
float wrapAngle(float x) {
  return remainderf(x, 2.0f * PI);
}

} // namespace

void SegmentedRollController::invalidate(SegmentedRollControlOutput &out) {
  out = {};
  out.selected = true;
  recoveryPending = true;
}

void SegmentedRollController::updateAttitude(const float (&rollTargets)[CONTROL_AIRCRAFT_SLOTS],
                                             const RollFeedback &feedback, const ImuFeedback &imu,
                                             bool restart, SegmentedRollControlOutput &out) {
  const float dt = imu.dt;
  // 反馈中断时保留分段选择，禁止使用等效滚转替代。恢复首拍只重建一次历史。
  bool valid = feedback.valid && finiteRollValue(dt) && dt >= 1.0e-5f;
  for (int s = 0; s < aircraftCount() - 1; ++s)
    valid = valid && finiteRollValue(rollTargets[s]);
  if (!valid) return invalidate(out);
  out.selected = true;
  for (int child = 1; child < aircraftCount(); ++child) {
    const int parent = rollSegmentParent(child), s = child - 1;
    out.angleTarget[s] = rollTargets[s];
    const float phi = feedback.angle[parent];
    out.angleMean[s] = wrapAngle(phi + 0.5f * wrapAngle(feedback.angle[child] - phi));
    out.rateMean[s] = 0.5f * (feedback.rate[parent] + feedback.rate[child]);

    channels[s].updateAttitude(out.angleTarget[s], out.angleMean[s], dt, restart || recoveryPending);
  }
  out.valid = true;
}

void SegmentedRollController::updateRate(const ImuFeedback &imu, SegmentedRollControlOutput &out) {
  if (!out.valid) return;
  for (int s = 0; s < aircraftCount() - 1; ++s) {
    const auto result = channels[s].updateRate(out.rateMean[s], imu.dt);
    if (!finiteRollValue(result.pidOutput)) return invalidate(out);
    out.rateTarget[s] = result.rateTarget;
    out.pidOutputs[s] = result.pidOutput;
  }
  recoveryPending = false;
}
