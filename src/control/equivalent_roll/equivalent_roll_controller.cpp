#include "math/units.h"
#include "control/equivalent_roll/equivalent_roll_controller.h"
#include <cmath>
#include "math/math_constants.h"
#include "config/aircraft_config.h"
#include "parameters/control_parameters.h"
#include "links/interaircraft_comm.h"
using namespace ControlParameters;

void EquivalentRollController::updateAttitude(const ControlSample &input, const AircraftPeerState &peers,
                                               const RollFeedback &feedback, bool restartRoll,
                                               EquivalentRollResult &out) {
  const auto &intent = input.intent;
  const bool segmented = intent.roll != RollController::EquivalentPid;
  measureRoll(feedback, !segmented, out.roll);
  if (!segmented) {
    const float angle = out.roll.equivalentRollAngle;
    float target = intent.targets.roll;
    // 圆均值越过 ±π 时仍沿最短方向修正。
    if (!aircraftIsSingle() && fabsf(target - angle) > PI)
      target = angle + remainderf(target - angle, 2.0f * PI);
    pid.updateAttitude(target, angle, input.imu.dt, restartRoll);
  }
  if (aircraftIsSingle()) return;

  auto &configuration = out.configuration;
  measureConfiguration(input.imu, peers, configuration);
  if (configurationControlScale == 0.0f) return;
  const float maxRate = Units::toRadians(240.0f);
  for (int i = 0; i < 6; ++i) {
    configuration.angleErrors[i] = intent.targets.configuration[i] - configuration.measuredAngles[i];
    const float target = Kp_Flap * configuration.angleErrors[i];
    configuration.rateTargets[i] = constrain(target, -maxRate, maxRate);
  }
}

void EquivalentRollController::measureRoll(const RollFeedback &feedback, bool equivalent,
                                           EquivalentRollControlOutput &out) {
  float angle = 0, rate = 0;
  if (aircraftIsSingle()) {
    angle = feedback.angle[0];
    rate = feedback.rate[0];
  } else if (equivalent) {
    // 圆均值保留象限，角速度沿用原累加顺序。
    auto sumSin = sin(feedback.angle[0]);
    auto sumCos = cos(feedback.angle[0]);
    for (int i = 1; i < aircraftCount(); ++i) {
      sumSin += sin(feedback.angle[i]);
      sumCos += cos(feedback.angle[i]);
      rate += feedback.rate[i];
    }
    angle = atan2(sumSin, sumCos);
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

  out.equivalentRollAngle = angle;
  out.equivalentRollRate = rate;
}

void EquivalentRollController::updateRate(const ImuFeedback &imu, bool restartConfiguration,
                                           EquivalentRollResult &result) {
  if (!result.segmented.selected && !result.ibs.selected) {
    auto &roll = result.roll;
    const auto rate = pid.updateRate(roll.equivalentRollRate, imu.dt);
    roll.pidOutput = rate.pidOutput;
    roll.filteredPidOutput = rate.filteredPidOutput;
    roll.filteredPidOutputDerivative = rate.filteredPidOutputDerivative;
    roll.rateTarget = rate.rateTarget;
  }
  if (aircraftIsSingle()) return;
  // 切换滚转算法不影响独立构型环。关闭时使历史失效，重启首拍统一初始化。
  if (configurationControlScale == 0.0f) {
    configurationActive = false;
    return;
  }
  const bool first = restartConfiguration || !configurationActive;
  configurationActive = true;
  auto &out = result.configuration;
  for (int i = 0; i < 6; ++i) {
    const float error = out.rateTargets[i] - out.measuredRates[i];
    const float rateI = configurationIntegral[i].update(
        error, imu.dt, Ki_FLAP_RATE, i_limit_FLAP_RATE, first);
    out.pidOutputs[i] = configurationControlScale *
        (Kff_FLAP_RATE * out.rateTargets[i] + Kp_FLAP_RATE * error + rateI);
  }
}

void EquivalentRollController::measureConfiguration(const ImuFeedback &imu, const AircraftPeerState &peers,
                                      ConfigurationControlOutput &out) {
  if (aircraftId() != 1) {
    // 下游帧不含本机。首段用本机 IMU 作父端，后续同侧段用前一个槽位。
    // 例如 B 只可测量 BD、DF，C 只可测量 CE、EG。
    float parentAngle = imu.att[0], parentRate = imu.ang_vel_filtered[0];
    for (int i = aircraftId(); i < aircraftCount() - 1; i += 2) {
      out.measuredAngles[i] = peers.attitude[i][0] - parentAngle;
      out.measuredRates[i] = peers.rollRate[i] - parentRate;
      parentAngle = peers.attitude[i][0];
      parentRate = peers.rollRate[i];
    }
    return;
  }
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
