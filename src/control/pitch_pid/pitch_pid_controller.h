#pragma once
#include "control/error_integral.h"
#include "control/control_sample.h"
// 原控制律及历史由本对象保存；参数继续从 ControlParameters 读取。
class PitchPidController {
public:
  void prepare(bool controlModeChanged);
  void updateAttitude(float pitchTarget, bool enabled, const ImuFeedback &imu, PitchPidControlOutput &out);
  void updateRate(bool enabled, const ImuFeedback &imu, PitchPidControlOutput &out);

private:
  bool ModeChange = false;
  ErrorIntegral angleIntegral, rateIntegral;
  float previous_pitch_att = 0;
  float error_pitch = 0;
  float error_pitch_prev = 0;
  float pitch_des_prev = 0;
  float derivative_pitch = 0;
  float pitch_PID = 0;
};
