#include "control/roll_ibs/roll_ibs_feedback.h"
#include "math/math_constants.h"

bool RollIbsFeedback::read(const ControlSample &input, const RollFeedback &roll, bool reset,
                           RollIbsControlOutput &out) {
  if (aircraftCount() != 3 || !roll.valid) return false;
  const auto &imu = input.imu;
  const float dt = imu.dt;
  const float local = rollKinematicCoupling(imu.att, imu.ang_vel_filtered);
  if (!finiteRollValue(dt) || dt < 0.0005f || dt > 0.01f ||
      !finiteRollValue(local) || !finiteRollValue(imu.ang_acc[0])) return false;

  const float alpha = 1.0f - expf(-2.0f * PI * 30.0f * dt);
  for (int i = 0; i < 2; ++i) {
    const auto &peer = input.peers.dynamics[i];
    if (!peer.valid || input.linkUs - peer.receivedUs > 10000u ||
        !finiteRollValue(peer.acceleration) || !finiteRollValue(peer.coupling) ||
        !finiteRollValue(input.intent.targets.segmentedRoll[i])) return false;
    // 以两端 IMU 的短弧中点和平均 p 近似梁段积分。
    out.angleMean[i] = remainderf(roll.angle[0] +
        0.5f * remainderf(roll.angle[i + 1] - roll.angle[0], 2.0f * PI), 2.0f * PI);
    out.rateMean[i] = 0.5f * (roll.rate[0] + roll.rate[i + 1]);
    coupling[i] = 0.5f * (local + peer.coupling);
    // 对齐参考模型的离散惯性环节，先读上一拍，再更新滤波器。
    if (reset) filtered[i] = 0;
    out.acceleration[i] = filtered[i];
    filtered[i] += alpha * (0.5f * (imu.ang_acc[0] + peer.acceleration) - filtered[i]);
  }
  return true;
}
