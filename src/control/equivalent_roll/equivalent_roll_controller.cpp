#include "math/units.h"
#include "control/equivalent_roll/equivalent_roll_controller.h"
#include "control/control_modes.h"
#include <cmath>
#include "config/aircraft_config.h"
#include "parameters/control_parameters.h"
#include "interaircraft_comm/interaircraft_comm.h"
using namespace ControlParameters;

void EquivalentRollController::update(const ControlSample &input, const AircraftPeerState &peers,
                                      const RollFeedback &feedback, bool changed, bool segmented,
                                      bool rollChanged, EquivalentRollResult &out) {
  const auto &intent = input.intent;
  const bool enabled = isStabilizedMode(intent.mode);
  pid.prepare(changed, rollChanged);
  updateRoll(intent.targets.roll, enabled && !segmented, feedback, input.imu, out.roll);
  if (!aircraftIsSingle()) {
    updateConfiguration(intent.targets.configuration, enabled, input.imu, peers, out.configuration);
  }
}

void EquivalentRollController::updateRoll(float rollTarget, bool enabled, const RollFeedback &feedback, const ImuFeedback &imu,
              EquivalentRollControlOutput &out) {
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

  const auto result = pid.updateMeasured(rollTarget, angle, rate, enabled, imu.dt, imu.rollIntegralDt);
  out = {result.pidOutput, result.filteredPidOutput,
                                 result.filteredPidOutputDerivative, angle, result.rateTarget, rate};
}

void EquivalentRollController::updateConfiguration(const float (&targets)[6], bool enabled, const ImuFeedback &imu, const AircraftPeerState &peers, ConfigurationControlOutput &out) {
  measureConfiguration(imu, peers, out);
  // 非闭环周期不更新积分历史；保留最近的构型误差供主 mixer 使用。
  for (float &command : out.pidOutputs) command = 0;
  for (float &rateTarget : out.rateTargets) rateTarget = 0;
  if (configurationControlScale == 0.0f || Ki_FLAP_RATE == 0.0f) {
    for (auto &integral : configurationIntegral) integral.reset();
  }
  if (configurationControlScale == 0.0f) {
    for (float &error : out.angleErrors) error = 0;
    return;
  }
  if (aircraftId() != 1 || aircraftIsSingle() || !enabled) return;

  // AB, AC, BD, CE, DF, EG share the gain but retain separate histories.
  const float maxRate = Units::toRadians(240.0f);
  for (int i = 0; i < 6; ++i) {
    out.angleErrors[i] = targets[i] - out.measuredAngles[i];
    const float target = Kp_Flap * out.angleErrors[i];
    out.rateTargets[i] = constrain(target, -maxRate, maxRate);
    const float error = out.rateTargets[i] - out.measuredRates[i];
    const float rateI = configurationIntegral[i].update(
        error, imu.rollIntegralDt, Ki_FLAP_RATE, i_limit_FLAP_RATE);
    out.pidOutputs[i] = configurationControlScale *
        (Kff_FLAP_RATE * out.rateTargets[i] + Kp_FLAP_RATE * error + rateI);
  }
}

void EquivalentRollController::measureConfiguration(const ImuFeedback &imu, const AircraftPeerState &peers,
                                      ConfigurationControlOutput &out) {
  out.measuredAngles[0] = peers.attitude[0][0] - imu.att[0];
  out.measuredAngles[1] = peers.attitude[1][0] - imu.att[0];
  out.measuredAngles[2] = peers.attitude[2][0] - peers.attitude[0][0];
  out.measuredAngles[3] = peers.attitude[3][0] - peers.attitude[1][0];
  out.measuredAngles[4] = peers.attitude[4][0] - peers.attitude[2][0];
  out.measuredAngles[5] = peers.attitude[5][0] - peers.attitude[3][0];
  out.measuredRates[0] = peers.rollRate[0] - imu.ang_vel_filtered[0];
  out.measuredRates[1] = peers.rollRate[1] - imu.ang_vel_filtered[0];
  out.measuredRates[2] = peers.rollRate[2] - peers.rollRate[0];
  out.measuredRates[3] = peers.rollRate[3] - peers.rollRate[1];
  out.measuredRates[4] = peers.rollRate[4] - peers.rollRate[2];
  out.measuredRates[5] = peers.rollRate[5] - peers.rollRate[3];
}
