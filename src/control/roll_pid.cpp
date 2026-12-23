#include "control/roll_pid.h"
#include "math/units.h"
#include "math/math_constants.h"
#include "parameters/control_parameters.h"
#include "system/flight_clock.h"

using namespace ControlParameters;

void RollPid::prepare(bool integralControlEnabled, bool controlModeChanged, bool resetHistory) {
  if (resetHistory) {
    roll_des_prev = 0;
    error_roll_prev = 0;
    roll_PID_lpf = 0;
    roll_PID_prev = 0;
    roll_PID_dot_lpf = 0;
    roll_pid_dot_initialized = false;
  }
  i_valid = integralControlEnabled ? 1.0f : 0.0f;
  ModeChange = controlModeChanged || resetHistory;
  if (ModeChange || !integralControlEnabled) {
    integral_roll_prev_ol = 0;
    integral_roll_prev_il = 0;
  }
}

RollPid::Result RollPid::updateMeasured(float rollTarget, float angle, float rate, bool enabled) {
  // 手动模式保留原有滤波历史供前馈使用，禁用时不推进 PID。
  if (!enabled) return {0, roll_PID_lpf, roll_PID_dot_lpf, 0};
  error_roll = rollTarget - angle;
  integral_roll_ol = i_valid > 0.0f ? integral_roll_prev_ol + error_roll * dt : 0.0f;
  integral_roll_ol =
  constrain(integral_roll_ol, -i_limit_roll_angle,
      i_limit_roll_angle);
  if (ModeChange == 1)
  {
    integral_roll_ol = 0;
  }
  float roll_des_ol = Kp_roll_angle * error_roll + i_valid * Ki_roll_angle * integral_roll_ol;
  roll_des_ol = constrain(roll_des_ol, -Units::toRadians(240.0f), Units::toRadians(240.0f));
  roll_des_ol = (1.0 - B_loop_roll) * roll_des_prev + B_loop_roll * roll_des_ol;
  error_roll = roll_des_ol - rate;
  integral_roll_il = i_valid > 0.0f ? integral_roll_prev_il + error_roll * dt : 0.0f;
  integral_roll_il =
  constrain(integral_roll_il, -i_limit_roll_rate,
      i_limit_roll_rate);
  if (ModeChange == 1)
  {
    integral_roll_il = 0;
  }
  derivative_roll = (error_roll - error_roll_prev) / dt;
  roll_PID = (Kff_roll_rate * roll_des_ol + Kp_roll_rate * error_roll +
      i_valid * Ki_roll_rate * integral_roll_il +
      Kd_roll_rate * derivative_roll);
  float tau_roll_pid = 1.0f / ((2 * PI) * roll_pid_lpf_fc);
  float alpha_roll_pid = dt / (tau_roll_pid + dt);
  roll_PID_lpf = roll_PID_lpf + alpha_roll_pid * (roll_PID - roll_PID_lpf);
  if (!roll_pid_dot_initialized)
  {
    roll_PID_prev = roll_PID;
    roll_PID_dot = 0.0f;
    roll_PID_dot_lpf = 0.0f;
    roll_pid_dot_initialized = true;
  }
  else
  {
    if (dt > 1.0e-6f)
    {
      roll_PID_dot = (roll_PID - roll_PID_prev) / dt;
    }
    else
    {
      roll_PID_dot = 0.0f;
    }
    if (roll_pid_dot_lpf_fc > 0.0f && dt > 1.0e-6f)
    {
      float tau_dot = 1.0f / ((2 * PI) * roll_pid_dot_lpf_fc);
      float alpha_dot = dt / (tau_dot + dt);
      roll_PID_dot_lpf =
      roll_PID_dot_lpf + alpha_dot * (roll_PID_dot - roll_PID_dot_lpf);
    }
    else
    {
      roll_PID_dot_lpf = roll_PID_dot;
    }
    roll_PID_prev = roll_PID;
  }
  integral_roll_prev_ol = integral_roll_ol;
  integral_roll_prev_il = integral_roll_il;
  error_roll_prev = error_roll;
  roll_des_prev = roll_des_ol;
  return {roll_PID, roll_PID_lpf, roll_PID_dot_lpf, roll_des_ol};
}
