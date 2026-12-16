#include "control/equivalent_roll_pid_controller.h"
#include "control/control_output.h"
#include <cmath>

void EquivalentRollPidController::update(float rollTarget, bool enabled, const RollFeedback &feedback) {
  float angle = 0, rate = 0;
  if (aircraftIsSingle()) {
    angle = feedback.angle[0];
    rate = feedback.rate[0];
  } else if (enabled) {
    // 保留原等效 PID 的角度公式、角速度累加顺序和反馈使用规则。
    auto sumSin = sin(feedback.angle[0]);
    auto sumCos = cos(feedback.angle[0]);
    for (int i = 1; i < aircraftCount(); ++i) {
      sumSin += sin(feedback.angle[i]);
      sumCos += cos(feedback.angle[i]);
      rate += feedback.rate[i];
    }
    angle = atan(sumSin / sumCos);
    rate = (rate + feedback.rate[0]) / static_cast<double>(aircraftCount());
  } else if (feedback.valid) {
    // 分段和手动模式只记录测量值，沿用分段日志的圆均值算法。
    float sumSin = 0, sumCos = 0;
    for (int i = 0; i < aircraftCount(); ++i) {
      sumSin += sinf(feedback.angle[i]);
      sumCos += cosf(feedback.angle[i]);
      rate += feedback.rate[i];
    }
    angle = atan2f(sumSin, sumCos);
    rate /= aircraftCount();
  }

  const auto result = pid.updateMeasured(rollTarget, angle, rate, enabled);
  equivalentRollControlOutput = {result.pidOutput, result.filteredPidOutput,
                                 result.filteredPidOutputDerivative, angle, result.rateTarget, rate};
}
