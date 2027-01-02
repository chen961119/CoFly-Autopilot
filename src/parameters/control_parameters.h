#pragma once

#include <stdint.h>

// 控制器可调参数；运行状态和积分/滤波历史不放在此处。
// 默认值在 control_parameters.cpp，注册元数据在 parameter_registry.cpp。
namespace ControlParameters {
extern int32_t pitch_controller; // 0 PID，1 INDI；多机时从机跟随 A。
extern float Trim_pitch_angle;
extern float k_Clp;
extern int32_t flight_mode; // 主机飞行模式，0 手动，1 增稳。
extern int32_t brake_enabled; // 主机刹车开关，0 关闭、1 启用。
extern float brake_aileron_offset; // 主机刹车时两路副翼的归一化下偏偏置，0～1。
extern float elevator_aileron_gain; // 本机升降舵到两路副翼的归一化交联系数，负值为反向。
// 滚转、俯仰和构型限制乘 Ki 前的误差积分；偏航限制乘 Ki 后的 I 项。
extern float i_limit_roll_angle, i_limit_roll_rate;
extern float i_limit_pitch_angle, i_limit_pitch_rate;
extern float i_limit_yaw_rate;
extern float i_limit_FLAP_RATE;
extern float maxRoll;
extern float maxPitch;
extern float maxYawRate;
extern float V_cruise; // 偏航协调转弯计算使用的巡航空速，m/s。
extern int32_t airspeed_control_enabled; // 0 油门直通，1 增稳时空速 PI。
extern float airspeed_min, airspeed_max; // 空速 PI 目标及俯仰 INDI、滚转 IBS 舵效共用的空速范围，m/s。
inline float effectivenessSpeedRatio(float speed, float reference) {
  // SD 升级或单项在线修改时上下限可能暂时倒置，回退参考舵效。
  if (airspeed_min <= 0.0f || airspeed_max <= airspeed_min) return 1.0f;
  const float bounded = speed < airspeed_min ? airspeed_min : (speed > airspeed_max ? airspeed_max : speed);
  return bounded / reference;
}
extern float throttle_cruise; // 空速 PI 的基础油门，0～1。
extern float Kp_airspeed, Ki_airspeed; // 油门/(m/s)、油门/(m/s*s)。
extern float airspeed_lpf_hz; // 控制器反馈一阶低通截止频率；0 直通。
extern float ibs_roll_segment_length_m; // 三机 BA、AC 共用的相邻机身中心距，m。
extern float ibs_roll_k1; // 分段滚转角误差增益，1/s。
extern float ibs_roll_k2; // 分段滚转角速度误差增益，1/s。
extern float ibs_roll_angle_jerk; // 角度指令模型的角加速度上限，rad/s²。
extern float ibs_roll_angle_h_s; // 角度指令模型预测步长，s，0 跟随实测周期。
extern float ibs_roll_rate_jerk; // 角速度指令模型的角加速度变化率上限，rad/s³。
extern float ibs_roll_rate_h_s; // 角速度指令模型预测步长，s，0 跟随实测周期。
extern float ibs_roll_increment_gain; // 三机 BA、AC 共用的角加速度增量系数。
extern float ibs_roll_eff; // 分配使用本机同向副翼对的法向加速度舵效，(m/s²)/rad。
extern float ibs_roll_eff_ref_mps;
extern float ibs_roll_up_deg, ibs_roll_down_deg; // 上、下实测行程均为正幅值，单位 °。
constexpr unsigned ibs_roll_delay_max_ms = 50;
extern float ibs_roll_servo_delay_ms, ibs_roll_servo_tau_ms, ibs_roll_rate_limit_rad_s;
extern int32_t roll_controller; // 多机主机增稳：0 等效 PID，1 分段 PID，2 三机分段 IBS。
extern float Kp_roll_angle;
extern float Ki_roll_angle;
extern float B_loop_roll;
extern float Kp_pitch_angle;
extern float Ki_pitch_angle;
extern float B_loop_pitch;
extern float roll_pid_rate_limit_dps; // 等效、分段滚转 PID 目标角速度限幅，°/s。
extern float pitch_pid_rate_limit_dps; // 俯仰 PID 目标 q 限幅，°/s。
extern float Kp_Flap;
extern float configurationAngle; // 主机对称上反角指令（度），正值左加右减，默认 0。
extern float configurationControlScale; // 等效滚转的构型输出系数，范围 0～2，默认 0。
extern float indi_pitch_angle_gain; // 俯仰角误差增益，1/s。
extern float indi_pitch_ff_limit_dps; // 目标俯仰角导数前馈的滤波前限幅，°/s。
extern float indi_pitch_q_limit_dps; // 俯仰 INDI 目标 q 限幅，°/s。
extern float indi_pitch_increment_gain; // 本机升降舵的增量修正系数。
extern float indi_pitch_q_gain;
extern float indi_pitch_effectiveness;
extern float indi_pitch_eff_ref_mps; // 上述参考舵效对应的本机空速，m/s。
extern float indi_pitch_up_deg, indi_pitch_down_deg; // 从中立到两个端点的实测角度，均填正数，单位 °。
extern float indi_pitch_servo_delay_ms;
extern float indi_pitch_servo_tau_ms;
extern float indi_pitch_rate_limit_rad_s;
extern float indi_pitch_cmd_lpf_fc_hz;
extern float Kp_roll_rate;
extern float Ki_roll_rate;
extern float Kd_roll_rate;
extern float Kp_pitch_rate;
extern float Ki_pitch_rate;
extern float Kd_pitch_rate;
extern float Kff_roll_rate;
extern float Kff_pitch_rate;
extern float Kff_yaw_rate;
extern float Kff_FLAP_RATE;
extern float Kp_FLAP_RATE;
extern float Ki_FLAP_RATE;
extern float Kp_yaw_rate;
extern float Ki_yaw_rate;
extern float Kd_yaw_rate;
extern float roll_pid_lpf_fc;
extern float pitch_des_local_rate_lpf_fc;
extern float roll_pid_dot_lpf_fc;
} // namespace ControlParameters

// 执行器软件脉宽上下限（us），本机 SD 参数；方向和 trim 不改变其物理含义。
extern int32_t pwm_servo1_min_us, pwm_servo1_max_us;
extern int32_t pwm_servo2_min_us, pwm_servo2_max_us;
extern int32_t pwm_servo3_min_us, pwm_servo3_max_us;
extern int32_t pwm_servo4_min_us, pwm_servo4_max_us;
extern int32_t pwm_servo5_min_us, pwm_servo5_max_us;

// 映射模式决定输入范围：0 接收 -1..1，按 min/trim/max；1 接收 0..1，按 min/max。
extern int32_t pwm_channel1_mode, pwm_channel2_mode, pwm_channel3_mode, pwm_channel4_mode,
    pwm_channel5_mode;
// 执行器方向和绝对 trim（us）；模式 1 的 trim 仅用于上电、锁定及异常回退。
extern int32_t pwm_channel1_rev, pwm_channel2_rev, pwm_channel3_rev, pwm_channel4_rev,
    pwm_channel5_rev;
extern float pwm_channel1_trim, pwm_channel2_trim, pwm_channel3_trim, pwm_channel4_trim,
    pwm_channel5_trim;
