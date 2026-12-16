#pragma once

// 单路滚转 PID。等效控制器和各分段各持有自己的历史，不直接发布全局输出。
class RollPid {
public:
  struct Result {
    float pidOutput, filteredPidOutput, filteredPidOutputDerivative, rateTarget;
  };

  // 切换滚转算法或分段数据恢复时重置历史，普通模式切换只清积分。
  void prepare(bool integralControlEnabled, bool controlModeChanged, bool resetHistory);
  Result updateMeasured(float rollTarget, float angle, float rate, bool enabled = true);

private:
  bool ModeChange = false;
  float i_valid = 0;
  bool roll_pid_dot_initialized = false;
  float error_roll = 0;
  float error_roll_prev = 0;
  float roll_des_prev = 0;
  float integral_roll_ol = 0;
  float integral_roll_prev_ol = 0;
  float integral_roll_il = 0;
  float integral_roll_prev_il = 0;
  float derivative_roll = 0;
  float roll_PID = 0;
  float roll_PID_lpf = 0;
  float roll_PID_prev = 0;
  float roll_PID_dot = 0;
  float roll_PID_dot_lpf = 0;
};
