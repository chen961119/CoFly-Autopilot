#include "math/units.h"
#include "parameters/control_parameters.h"

namespace ControlParameters {
int32_t pitch_controller = 0; // 保留原默认 PID 选择，用于增稳模式。
float Trim_pitch_angle = 3.0;// degree
float k_Clp = 0.018;//0.0003125 / Units::toRadians(1.0f);
int32_t flight_mode = 0;
int32_t brake_enabled = 0;
float brake_aileron_offset = 0.2f; // 刹车副翼偏置，最终按各机 PWM 行程映射。
float elevator_aileron_gain = -0.05f; // 本机升降舵到两路副翼交联，默认等效于 -elevator/20。
// 滚转/俯仰/构型沿用原公共 i_limit 的误差积分限幅；偏航改为限制 I 项输出。
float i_limit_roll_angle = 0.8f;//Units::toRadians(45.0f);
float i_limit_roll_rate = 0.8f;//Units::toRadians(45.0f);
float i_limit_pitch_angle = 0.8f;//Units::toRadians(45.0f);
float i_limit_pitch_rate = 0.8f;//Units::toRadians(45.0f);
float i_limit_yaw_rate = 0.1f; // 乘 Ki 后的积分控制量上限。
float i_limit_FLAP_RATE = 0.8f;//Units::toRadians(45.0f); // 六路构型角速度环使用同一组构型参数。

float maxRoll = 80.0;        // 最大滚转期望；角度模式为 °，角速度模式为 °/s。
float maxPitch = 60.0;       // 最大俯仰期望；单位随控制模式变化。
float maxYawRate = 40.0;        // 最大偏航角速度期望，单位 °/s。

float V_cruise = 13.0f;      // 巡航空速（m/s）。
int32_t airspeed_control_enabled = 0;
float airspeed_min = 10.0f;
float airspeed_max = 20.0f;
float throttle_cruise = 0.5f;
float Kp_airspeed = 0.04f;
float Ki_airspeed = 0.01f;
float airspeed_lpf_hz = 2.0f;

float B_loop_roll = 1.0;     // 滚转外环阻尼系数，范围 0～1。
float B_loop_pitch = 1.0;    // 俯仰外环阻尼系数，范围 0～1。
float roll_pid_rate_limit_dps = 240.0f;
float pitch_pid_rate_limit_dps = 240.0f;


// INDI 的 q、dq 抬头为正；升降舵偏角 delta_e 下偏为正，单位 rad。
float indi_pitch_angle_gain = 5.0f;
float indi_pitch_ff_limit_dps = 10.0f;
float indi_pitch_q_limit_dps = 120.0f;
float indi_pitch_increment_gain = 0.7f;
float indi_pitch_q_gain = 25.0f;           // 单位 1/s；dq_des = Kq * (q_des - q_filtered)。
float indi_pitch_effectiveness = -275.0f; // 参考空速下的舵效 (rad/s^2)/rad，负值表示下偏使俯仰角加速度减小。
float indi_pitch_eff_ref_mps = 15.0f; // 升降舵舵效的参考空速，m/s。
// 上、下偏角为正幅值，单位 °。默认上偏 15°、下偏 20°，可在各机 SD 中分别设置。
float indi_pitch_up_deg = 15.0f;
float indi_pitch_down_deg = 20.0f;
float indi_pitch_servo_delay_ms = 10.0f; // 估计模型的纯延迟，ms；按命令时间戳零阶保持。
float indi_pitch_servo_tau_ms = 15.0f;   // 估计模型的一阶时间常数，ms；延迟后的命令还需经过此响应过程。
float indi_pitch_rate_limit_rad_s = Units::toRadians(800.0f); // 舵偏命令限速，rad/s；每周期允许变化量为该值乘 dt。
float indi_pitch_cmd_lpf_fc_hz = 6.0f;      // 舵偏命令的一阶低通截止频率，Hz；非正值关闭此低通。

// 多机增稳由主机选择。只有前两种模式共用下面的 PID 参数。
float ibs_roll_segment_length_m = 1.5f;
float ibs_roll_k1 = 0.5f;
float ibs_roll_k2 = 24.0f;
float ibs_roll_angle_jerk = 6.0f;
float ibs_roll_angle_h_s = 0.14f;
float ibs_roll_rate_jerk = 130.0f;
float ibs_roll_rate_h_s = 0.0f;
float ibs_roll_increment_gain = 0.2f;
// 以参考空速下的本机标定值近似所有位置的同向副翼舵效。
float ibs_roll_eff = -233.68124f;
float ibs_roll_eff_ref_mps = 15.0f;
float ibs_roll_up_deg = 12.0f;
float ibs_roll_down_deg = 24.0f;
float ibs_roll_servo_delay_ms = 10.0f;
float ibs_roll_servo_tau_ms = 15.0f;
float ibs_roll_rate_limit_rad_s = Units::toRadians(800.0f);
int32_t roll_controller = 0; // 0 等效 PID，1 分段 PID，2 三机分段 IBS。

// roll pid
float Kff_roll_rate = 0.137509868f;  // 滚转角速度前馈增益。
float Kp_roll_angle = 7.5f;  // 滚转角比例增益。
float Ki_roll_angle = 0.0f;   // 滚转角积分增益。
float Kp_roll_rate = 0.171887338f;   // 滚转角速度比例增益。
float Ki_roll_rate = 0.114591561f;    // 滚转角速度积分增益。
float Kd_roll_rate = 0.0002; // 滚转角速度微分增益；增大前应检查输出噪声。

// pitch pid
float Kff_pitch_rate = 0.572957814f;
float Kp_pitch_angle = 3.6f; // 俯仰角比例增益。
float Ki_pitch_angle = 0.0f;  // 俯仰角积分增益。
float Kp_pitch_rate = 0.315126777f;  // 俯仰角速度比例增益。
float Ki_pitch_rate = 0.286478907f;  // 俯仰角速度积分增益。
float Kd_pitch_rate = 0.0f; // 俯仰角速度微分增益；当前设为零。

float Kff_yaw_rate = 0.03;
float Kp_yaw_rate = 0.1;           // 偏航角速度比例增益。
float Ki_yaw_rate = 0.03;          // 偏航角速度积分增益。
float Kd_yaw_rate = 0.0f;       // 偏航角速度微分增益；当前设为零。


float Kp_Flap = 6.0f;         // 襟翼角度比例增益。
float configurationAngle = 0.0f; // 度，独立于构型 PID 的开关。
float configurationControlScale = 0.0f; // 仅等效滚转使用，0 关闭构型修正，1 为原倍率。
float Kff_FLAP_RATE = 0.114591561f;
float Kp_FLAP_RATE = 0.229183123f;
float Ki_FLAP_RATE = 0.229183123f;



float roll_pid_lpf_fc = 7.0f; // 7hz指令滤波
float pitch_des_local_rate_lpf_fc = 5.0f; // INDI 目标角差分前馈的一阶低通截止频率，Hz；非正值直通，不是 q 反馈截止频率。
float roll_pid_dot_lpf_fc = 10.0f; // 先给个截止频率参数，后面可调
} // namespace ControlParameters

// PWM——OUTPUT
