#pragma once
#include "control/control_sample.h"
#include "control/control_filters.h"
// 单机俯仰 INDI：内外环共用本次 IMU 快照，状态由增稳任务持有。
// 内部用物理PWM计算；模式0的indiOutput为抬头正归一化控制量，mixer取负后作为elevator。
class PitchIndiController {
public:
  void updateAttitude(float theta_ref_rad, const ImuFeedback &imu, bool restart);
  void updateRate(const ImuFeedback &imu, uint32_t sampleUs, IndiPitchControlOutput &out);
private:
  float q_ref_rad_s = 0; // 两次角度外环之间保持
  // 500 Hz 下覆盖注册表允许的最大 200 ms 延迟，额外留出采样抖动余量。
  static constexpr unsigned capacity = 128;
  struct Entry { uint32_t timeUs; float pwmUs; };
  Entry history[capacity]{};
  unsigned next = 0, count = 0;
  float delayedPwm(uint32_t now, float command, float trim);
  // 均为 rad、下偏为正：模型估计舵偏（增量基准）、上次最终命令舵偏（限速基准）。
  float delta_e_hat_rad = 0, delta_e_cmd_prev_rad = 0;
  FilteredDerivative targetDerivative;
};
