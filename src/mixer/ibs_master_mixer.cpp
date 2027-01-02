#include "mixer/ibs_master_mixer.h"
#include "control/roll_common/roll_feedback.h"
#include "parameters/control_parameters.h"
#include "math/units.h"
#include <Arduino.h>
#include <cmath>

using namespace ControlParameters;

void IbsAllocator::update(const ControlSample &sample, RollIbsControlOutput &out) {
  // BA、AC 从左向右。left = ΔaA − ΔaB，right = ΔaC − ΔaA。
  const float u = out.increment[0], vAC = out.increment[1];
  // 段长将两段滚转角加速度增量 (rad/s²) 换成相邻机身的法向加速度差 (m/s²)。
  const float length = ibs_roll_segment_length_m;
  const float gain = ibs_roll_increment_gain;
  float left = length * (gain * u);
  float right = length * (gain * vAC);
#if defined(COFLY_BUILD_SIL) && COFLY_BUILD_SIL
  // Only explicit SIL trials can override the uniform gain for historical comparisons.
  if (ibsAllocationSettings.trial) {
    const float kc = ibsAllocationSettings.common, kd = ibsAllocationSettings.opposing;
    if (kc == kd) {
      left = length * (kc * u);
      right = length * (kc * vAC);
    } else {
      const float common = 0.5f * kc * (u + vAC);
      const float bending = 0.5f * kd * (u - vAC);
      left = length * (common + bending);
      right = length * (common - bending);
    }
  }
#endif
  // BA、AC 的两端等大反向。两段增量 dL、dR 对应 B=dL、A=dR−dL、C=−dR。
  // [left; right] = [−(GA+GB), GA; GA, −(GA+GC)] [dL; dR]，公共空速倍率单独处理。
  const float ga = ibs_roll_eff_a, gb = ibs_roll_eff_b, gc = ibs_roll_eff_c;
  const float det = ga * gb + ga * gc + gb * gc; // 三个舵效均为负，展开后各项均为正。
  const float v = sample.rollAirspeed;
  // 与俯仰 INDI 共享空速控制的限幅。主机空速缺失或过期时使用参考舵效。
  const float ratio = finiteRollValue(v) && v > 0 ? effectivenessSpeedRatio(v, ibs_roll_eff_ref_mps) : 1.0f;
  const float scale = 1.0f / (det * ratio * ratio);
  const float dL = (-(ga + gc) * left - ga * right) * scale;
  const float dR = (-(ga + gb) * right - ga * left) * scale;
  const float target[] = {position[0] + (dR - dL), position[1] + dL, position[2] - dR};

  // 共同比例限制行程，再同步从上一拍走向新目标。
  const float up = Units::toRadians(ibs_roll_up_deg), down = Units::toRadians(ibs_roll_down_deg);
  float travel = 1.0f;
  for (float angle : target) {
    if (angle < -up) travel = fminf(travel, -up / angle);
    if (angle > down) travel = fminf(travel, down / angle);
  }
  const float step = ibs_roll_rate_limit_rad_s * sample.imu.dt;
  float peak = 0.0f;
  for (int j = 0; j < 3; ++j) {
    out.estimatedRad[j] = position[j];
    peak = fmaxf(peak, fabsf(travel * target[j] - previous[j]));
  }
  const float slew = peak > step ? step / peak : 1.0f;
  for (int j = 0; j < 3; ++j) {
    previous[j] += slew * (travel * target[j] - previous[j]);
    out.deflectionRad[j] = previous[j];
  }
  servo.update(sample.sampleUs, sample.imu.dt, position, out.deflectionRad);
}

RollAllocation mixIbsRoll(const RollIbsControlOutput &out) {
  RollAllocation roll{};
  if (!out.valid || aircraftCount() != 3) return roll;
  // A 机用实测行程归一化，三机再按各自的 PWM 端点输出。
  for (int j = 0; j < 3; ++j) {
    const float angle = out.deflectionRad[j];
    const float travel = Units::toRadians(angle < 0.0f ? ibs_roll_up_deg : ibs_roll_down_deg);
    const float value = travel > 0.0f ? constrain(angle / travel, -1.0f, 1.0f) : 0.0f;
    roll.aircraft[j] = {value, value};
  }
  return roll;
}
