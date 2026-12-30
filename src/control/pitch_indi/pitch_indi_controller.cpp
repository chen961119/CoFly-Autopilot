#include "math/units.h"
#include "control/pitch_indi/pitch_indi_controller.h"
#include "control/pitch_common/pitch_kinematics.h"
#include "control/control_output.h"
#include "parameters/control_parameters.h"
#include "system/flight_clock.h"
#include "sensors/sensor_processing.h"
#include "mixer/actuators/actuator_pwm_mapping.h"
using namespace ControlParameters;

// 单机俯仰 INDI（Incremental Nonlinear Dynamic Inversion，增量非线性动态逆）。
// 主机和从机都复用本控制器；它只求本机升降舵，不在这里做机间混控。
//
// 角度外环和角速度内环的计算链：
//   theta_ref_rad -> theta_dot_cmd_rad_s -> q_ref_rad_s -> q_dot_ref_rad_s2
//   -> delta_delta_e_rad -> delta_e_cmd_rad -> indiOutput（抬头为正的归一化俯仰控制量）。
//   q_dot_ref 是虚拟控制量（目标俯仰角加速度）；delta_delta_e 是 Delta(delta_e)，即舵偏增量。
// 命名采用 INDI 文献常用符号，工程后缀规则和旧名对照见 docs/indi-variable-naming.md。
// ref=参考值，cmd=命令，f=滤波，hat=估计，dot=时间导数，prev=上一周期，meas=测量。
//
// 本文件的符号与单位：
//   theta_ref_rad 与快照中的 att 均为 rad，抬头为正。
//   全局及内部角速度为 rad/s、角加速度为 rad/s²。
//   这里 q 是俯仰角速度，不是四元数，也不是动压；r 是机体 Z 轴角速度。
//   delta_e_*：升降舵偏角，rad，下偏为正，上偏为负。
//   当前标定的 indi_pitch_effectiveness < 0：下偏产生负俯仰角加速度。
//   pwm_*_us：内部物理 PWM，μs，用于命令换算和延迟队列。
//   indiOutput：通道逆映射后取负；模式 0 为抬头正的有符号控制量，不是角加速度。
//   模式 1 取负后为 -1..0，不具备以配平为零的有符号语义；当前升降舵应使用模式 0。
//   参数对应：K_q = indi_pitch_q_gain，G_qe = indi_pitch_effectiveness。
//   K_q 单位 1/s，G_qe 单位 (rad/s^2)/rad；参数存储名和参数值保持原约定。
//
// 模式 0 的零舵角 PWM=trim；模式 1 的零舵角 PWM=(min+max)/2。
// 从零舵角到上、下端点分别线性插值，通道 rev 决定两个端点的安装方向。
// 当前交联/前馈融合使用有符号贡献，通道3应保持模式0；模式1不自动转换整套混控坐标。

namespace {
// 仅供俯仰 INDI 使用，不改变油门杆的空速映射。10 至 20 m/s 以外保持端点值。
// 参数给出中点 15 m/s 的舵效。无有效空速（含超时）时退回参数值。
float pitchEffectiveness(float speed) {
  constexpr float minSpeed = 10.0f, maxSpeed = 20.0f;
  constexpr float midpoint = 0.5f * (minSpeed + maxSpeed);
  if (!finiteAirspeedValue(speed) || speed < 0.0f) return indi_pitch_effectiveness;
  const float ratio = constrain(speed, minSpeed, maxSpeed) / midpoint;
  return indi_pitch_effectiveness * (ratio * ratio);
}

float elevatorTravelRad(float measured_rad, float span_us) {
  if (span_us <= 0.0f) return 0.0f;
  return measured_rad > 0.0f ? measured_rad : span_us * indi_pitch_pwm_to_rad_k;
}
}

float PitchIndiController::delayedPwm(uint32_t now, float command, float trim) {
  history[next] = {now, command};
  next = (next + 1) % capacity;
  if (count < capacity) ++count;
  const uint32_t delayUs = static_cast<uint32_t>(indi_pitch_servo_delay_s * 1.e6f + 0.5f);
  // 零阶保持。无符号时间差允许 micros() 回绕，刚好命中时取该条命令。
  for (unsigned age = 1; age <= count; ++age) {
    const Entry &entry = history[(next + capacity - age) % capacity];
    if (now - entry.timeUs >= delayUs) return entry.pwmUs;
  }
  return trim;
}

void PitchIndiController::updateAttitude(float theta_ref_rad, const ImuFeedback &imu, bool restart) {
  // 延迟队列的有效长度同时标记首拍。切换时只丢弃历史，不逐条清空队列。
  if (restart && count != 0) {
    count = 0;
    delta_e_hat_rad = delta_e_cmd_prev_rad = 0.0f;
  }
  // 1. 目标斜率先限幅再低通，首次只有一个目标角，前馈为零。
  const float theta_ref_dot_f_rad_s = targetDerivative.update(theta_ref_rad, imu.dt,
      pitch_des_local_rate_lpf_fc, count == 0, Units::toRadians(10.0f));
  // 2. 俯仰角外环增益为 5 /s，与 PID 共用机体 q 换算，保留 INDI 的限幅。
  const float theta_dot_cmd_rad_s = (theta_ref_rad - imu.att[1]) * 5.0f + theta_ref_dot_f_rad_s;
  q_ref_rad_s = pitchBodyRateTarget(theta_dot_cmd_rad_s, imu, Units::toRadians(120.0f));
}

void PitchIndiController::updateRate(const ImuFeedback &imu, uint32_t sampleUs, IndiPitchControlOutput &out) {
  const float dt = imu.dt;
  // 3. 两侧分别使用实测角行程。某侧未标定时按该侧的 PWM 行程和旧斜率换算。
  const float pwm_trim_us = actuatorNeutralPwm(pwm_servo3_min_us, pwm_channel3_trim,
      pwm_servo3_max_us, pwm_channel3_mode);
  const float low_span_us = pwm_trim_us - pwm_servo3_min_us;
  const float high_span_us = pwm_servo3_max_us - pwm_trim_us;
  const bool reversed = pwm_channel3_rev < 0;
  const float up_rad = elevatorTravelRad(indi_pitch_up_rad, reversed ? high_span_us : low_span_us);
  const float down_rad = elevatorTravelRad(indi_pitch_down_rad, reversed ? low_span_us : high_span_us);
  // 4. 重启时舵机估计和限速基准均从配平开始。
  const float q_f_rad_s = imu.ang_vel_filtered[1];
  // 5. 角速度误差转为角加速度参考：q_dot_ref=K_q*(q_ref-q_f)。
  //    q_dot_ref 表示角加速度参考值，与反馈 q_dot_meas 区分。
  //    K_q 单位 1/s；例如默认 25 时，1 rad/s 的误差要求 25 rad/s^2 的修正。
  float q_dot_ref_rad_s2 = indi_pitch_q_gain * (q_ref_rad_s - q_f_rad_s);
  out.q_dot_ref = q_dot_ref_rad_s2;
  out.q_ref = q_ref_rad_s;
  out.q_f = q_f_rad_s;
  out.isValid = true;
  // 6. INDI 核心：用实测角加速度作为当前响应，求“还差多少舵偏”。
  //    局部增量模型：q_dot_new ~= q_dot_meas + G_qe*(delta_e_new-delta_e_hat)。
  //    反演得到：delta_delta_e = (q_dot_ref-q_dot_meas)/G_qe；默认取其 70%。
  //    imu.ang_acc[1] 已由传感器层差分、滤波，不是在这里对 q_ref 求导。
  //    delta_e_hat_rad 是舵机模型的实际舵偏估计，不是上次发出的目标舵偏。
  //    例：希望增加正俯仰角加速度、且当前响应不足，误差为正；
  //    G 为负，求得负舵偏增量，即升降舵向上修正，方向为抬头。
  //    indi_pitch_increment_gain 仅缩放本拍的舵偏增量。
  const float g_qe = pitchEffectiveness(imu.localAirspeed);
  const float delta_delta_e_rad = indi_pitch_increment_gain * (q_dot_ref_rad_s2 - imu.ang_acc[1]) / g_qe;
  float delta_e_cmd_rad = delta_e_hat_rad + delta_delta_e_rad;
  // 7. 约束舵面命令。先相对“上次最终命令”按 rad/s 限速，
  //    防止反演误差一次生成过大的动作。delta_e_step_max_rad=rad/s*秒，单位 rad。
  //    默认 13.96263402 rad/s、dt=0.002 s 时，每周期最多改变 0.027925268 rad。
  float delta_e_step_max_rad = indi_pitch_rate_limit_rad_s * dt;
  float delta_e_step_rad = delta_e_cmd_rad - delta_e_cmd_prev_rad;
  delta_e_step_rad = constrain(delta_e_step_rad, -delta_e_step_max_rad, delta_e_step_max_rad);
  delta_e_cmd_rad = delta_e_cmd_prev_rad + delta_e_step_rad;
  delta_e_cmd_rad = constrain(delta_e_cmd_rad, -up_rad, down_rad);
  // 首次仍从配平限速、限行程。用受限后的首条命令建立低通历史。
  delta_e_cmd_rad = filterControlValue(delta_e_cmd_rad, delta_e_cmd_prev_rad,
                                       indi_pitch_cmd_lpf_fc_hz, dt, count == 0);
  // 低通前限制目标；低通后确保 trim 在线修改导致范围变化时，旧滤波状态也不会越界。
  // 边界固定且上一状态合法时，一阶低通为凸组合，这第二次限幅通常不改变结果。
  delta_e_cmd_rad = constrain(delta_e_cmd_rad, -up_rad, down_rad);
  delta_e_cmd_prev_rad = delta_e_cmd_rad;
  // 物理行程坐标始终为 -1（上端点）到 +1（下端点），0 是该模式的零舵角。
  const float travel_rad = delta_e_cmd_rad < 0.0f ? up_rad : down_rad;
  const float deflection = travel_rad > 0.0f ? delta_e_cmd_rad / travel_rad : 0.0f;
  const float pwm_cmd_float_us = actuatorCommandToPwm(deflection, pwm_channel3_rev,
      pwm_servo3_min_us, pwm_trim_us, pwm_servo3_max_us, 0);
  // 8. 估计舵机实际到达的位置，供下一个控制周期作为增量反演基准。
  //    模型是“纯延迟 + 一阶响应”，并非读取了实际舵角，也不等同于命令瞬时到位。
  //    队列保存限幅后的浮点物理PWM，不在控制器内部量化为整数us。
  const float pwm_delayed_us = delayedPwm(sampleUs, pwm_cmd_float_us, pwm_trim_us);
  // 用相同的两段标定解读历史 PWM。在线收窄端点时，旧命令限制到新行程。
  const float delayed_deflection = constrain(actuatorPwmToCommand(pwm_delayed_us,
      pwm_channel3_rev, pwm_servo3_min_us, pwm_trim_us, pwm_servo3_max_us, 0), -1.0f, 1.0f);
  const float delta_e_delayed_rad = delayed_deflection * (delayed_deflection < 0.0f ? up_rad : down_rad);
  // 一阶舵机模型：估计舵偏逐渐追随“延迟后的目标舵偏”。
  // tau_actuator_s 很小时按即时跟随处理；否则 alpha=dt/(tau_actuator_s+dt)，tau_actuator_s 越大响应越慢。
  float tau_actuator_s = indi_pitch_servo_tau_s;
  if (tau_actuator_s < 1.0e-4f)
  {
    delta_e_hat_rad = delta_e_delayed_rad;
  }
  else
  {
    float alpha_actuator = dt / (tau_actuator_s + dt);
    delta_e_hat_rad += alpha_actuator * (delta_e_delayed_rad - delta_e_hat_rad);
  }
  // 模型只使用INDI自身的PWM命令，不包含稍后Mixer叠加的主机前馈。
  // 9. 发布控制过程量。delta_e_cmd 是命令，delta_e_hat 是模型估计，
  //     正常情况下二者会因延迟和舵机响应不同，不应当作同一个量理解。
  // 角速度目标、反馈及角加速度目标已在步骤 5 发布，不再重复保存一份。
  out.q_dot_meas = imu.ang_acc[1];
  out.delta_e_cmd = delta_e_cmd_rad;
  out.delta_e_hat = delta_e_hat_rad;
  // 出口取负以统一为抬头正；主/从 mixer 选用时再取负，恢复下偏正的舵面坐标。
  // 不在控制器内量化到整数 us；混控后统一应用 rev、trim 和最终物理 PWM 限幅。
  out.indiOutput =
      -actuatorPwmToCommand(pwm_cmd_float_us, pwm_channel3_rev,
          pwm_servo3_min_us, pwm_channel3_trim, pwm_servo3_max_us, pwm_channel3_mode);
}
