#pragma once
#include "control/control_sample.h"
#include "control/control_types.h"
// 单机俯仰 INDI：保存跨周期状态，使用全局姿态/角速度/角加速度和 dt 计算。
// 内部用物理PWM计算；模式0的indiOutput为抬头正归一化控制量，mixer取负后作为elevator。
class PitchIndiController {
public:
  // 模式切换时以当前目标（rad）作为差分起点，下一次有效更新重建舵机状态。
  void prepare(float theta_ref_rad, bool controlModeChanged);
  // enabled=false 只清空发布结果，不推进内部状态。
  void update(float theta_ref_rad, bool enabled, const ImuFeedback &imu, IndiPitchControlOutput &out);
private:
  // 延迟队列保存浮点物理 PWM，初始化为映射零点（模式 0 为 trim，模式 1 为端点中点）。
  static constexpr int pwm_delay_buffer_length = 64;
  // 是否已用零舵角初始化队列、舵偏估计及命令历史。
  bool initialized = false;
  float pwm_delay_buffer_us[pwm_delay_buffer_length] = {};
  // 下次写入的环形队列位置；不是最旧命令的固定下标。
  int pwm_delay_write_index = 0;
  // 均为 rad、下偏为正：模型估计舵偏（增量基准）、上次最终命令舵偏（限速基准）。
  float delta_e_hat_rad = 0, delta_e_cmd_prev_rad = 0;
  // 上次舵偏命令低通状态，rad；命令只在角度域低通一次。
  float delta_e_cmd_f_prev_rad = 0;
  // 目标角变化率的一阶低通状态，与机体角速度反馈滤波相互独立。
  bool theta_ref_dot_filter_initialized = false;
  // 上次目标角（rad）和滤波后的目标角变化率（rad/s）。
  float theta_ref_prev_rad = 0, theta_ref_dot_f_rad_s = 0;
};
