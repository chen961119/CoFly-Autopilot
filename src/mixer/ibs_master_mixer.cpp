#include "mixer/ibs_master_mixer.h"
#include "control/roll_common/roll_feedback.h"
#include "math/units.h"
#include "parameters/control_parameters.h"
#include <Arduino.h>
#include <cmath>

namespace {
// 白鹿原三机 flexible 配平点，10 m/s 的 b_de_L，(m/s²)/rad。
// tools/teensy_hitl/calibration/effectiveness.py 按 InitTony3 投影。
constexpr float up = Units::toRadians(12), down = Units::toRadians(24);
constexpr float effectiveness[] = {-103.85833f, -100.39639f, -100.39639f};
// 三机共用空速倍率，在求解 aA 时约掉。权重按有符号舵效的倒数计算。
constexpr float invA = 1.0f / effectiveness[0], invB = 1.0f / effectiveness[1],
                invC = 1.0f / effectiveness[2];
constexpr float invSum = invA + invB + invC;
static_assert(invSum != 0, "Singular three-aircraft IBS allocation");
}

void IbsAllocator::update(const ControlSample &sample, RollIbsControlOutput &out) {
  // BA、AC 从左向右。aA-aB=left，aC-aA=right，三机 IBS 舵角增量之和为零。
  const float u = out.increment[0], vAC = out.increment[1];
  const float gain = ControlParameters::ibs_roll_increment_gain;
  float left = 1.5f * (gain * u);
  float right = 1.5f * (gain * vAC);
#if defined(COFLY_BUILD_SIL) && COFLY_BUILD_SIL
  // Only explicit SIL trials can override the uniform gain for historical comparisons.
  if (ibsAllocationSettings.trial) {
    const float kc = ibsAllocationSettings.common, kd = ibsAllocationSettings.opposing;
    if (kc == kd) {
      left = 1.5f * (kc * u);
      right = 1.5f * (kc * vAC);
    } else {
      const float common = 0.5f * kc * (u + vAC);
      const float bending = 0.5f * kd * (u - vAC);
      left = 1.5f * (common + bending);
      right = 1.5f * (common - bending);
    }
  }
#endif
  // a_i = G_i * Δδ_i。两段加速度差保持不变，只用第三个方程确定公共分量。
  const float center = (left * invB - right * invC) / invSum;
  const float v = sample.rollAirspeed;
  const float ratio = finiteRollValue(v) && v > 0 ? constrain(v, 8.0f, 20.0f) / 10.0f : 1.0f;
  const float scale = 1.0f / (ratio * ratio);
  const float b = position[1] + (center - left) * invB * scale;
  const float c = position[2] + (center + right) * invC * scale;
  // 三路估计同参数、从零同步启动。直接闭合 A 机命令以免浮点余差累积。
  const float target[] = {-(b + c), b, c};

  // 共同比例限制行程，再同步从上一拍走向新目标，避免逐机裁剪破坏零和。
  float travel = 1.0f;
  for (float angle : target) {
    if (angle < -up) travel = fminf(travel, -up / angle);
    if (angle > down) travel = fminf(travel, down / angle);
  }
  const float step = Units::toRadians(800) * sample.imu.dt;
  float peak = 0.0f;
  for (int j = 0; j < 3; ++j) {
    out.estimatedRad[j] = position[j];
    peak = fmaxf(peak, fabsf(travel * target[j] - previous[j]));
  }
  const float slew = peak > step ? step / peak : 1.0f;
  for (int j = 1; j < 3; ++j)
    previous[j] += slew * (travel * target[j] - previous[j]);
  previous[0] = -(previous[1] + previous[2]);
  for (int j = 0; j < 3; ++j) out.deflectionRad[j] = previous[j];
  servo.update(sample.sampleUs, sample.imu.dt, position, out.deflectionRad);
}

RollAllocation mixIbsRoll(const RollIbsControlOutput &out) {
  RollAllocation roll{};
  if (!out.valid || aircraftCount() != 3) return roll;
  for (int j = 0; j < 3; ++j) {
    const float angle = out.deflectionRad[j];
    const float value = angle / (angle < 0 ? up : down);
    roll.aircraft[j] = {value, value};
  }
  return roll;
}
