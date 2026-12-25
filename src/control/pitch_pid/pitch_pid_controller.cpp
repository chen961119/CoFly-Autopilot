#include <Arduino.h>
#include "math/units.h"
#include "control/pitch_pid/pitch_pid_controller.h"
#include "parameters/control_parameters.h"
using namespace ControlParameters;

void PitchPidController::prepare(bool controlModeChanged) {
  ModeChange = controlModeChanged;
  if (ModeChange) {
    angleIntegral.reset();
    rateIntegral.reset();
  }
}
void PitchPidController::updateAttitude(float pitchTarget, bool enabled, const ImuFeedback &imu, PitchPidControlOutput &out) {
  out = {};
  if (!enabled) return;
  float pitch_des_ol;
  error_pitch = pitchTarget - imu.att[1];
  const float angleI = ModeChange ? 0.0f : angleIntegral.update(
      error_pitch, imu.dt, Ki_pitch_angle, i_limit_pitch_angle);
  derivative_pitch = (imu.att[1] - previous_pitch_att) / imu.dt;
  pitch_des_ol = Kp_pitch_angle * error_pitch + angleI;
  pitch_des_ol = (pitch_des_ol + sin(imu.att[0]) * imu.ang_vel_filtered[2]) /
  constrain(cos(imu.att[0]), 0.5, 1);
  pitch_des_ol = constrain(pitch_des_ol, -Units::toRadians(240.0f), Units::toRadians(240.0f));
  pitch_des_ol = (1.0 - B_loop_pitch) * pitch_des_prev + B_loop_pitch * pitch_des_ol;
  previous_pitch_att = imu.att[1];
  pitch_des_prev = pitch_des_ol;
  out.rateTarget = pitch_des_ol;
}

void PitchPidController::updateRate(bool enabled, const ImuFeedback &imu, PitchPidControlOutput &out) {
  if (!enabled) return;
  const float pitch_des_ol = out.rateTarget;
  error_pitch = pitch_des_ol - imu.ang_vel_filtered[1];
  const float rateI = ModeChange ? 0.0f : rateIntegral.update(
      error_pitch, imu.dt, Ki_pitch_rate, i_limit_pitch_rate);
  derivative_pitch = (error_pitch - error_pitch_prev) / imu.dt;
  pitch_PID =
  (Kff_pitch_rate * pitch_des_ol + Kp_pitch_rate * error_pitch + rateI +
      Kd_pitch_rate *
      derivative_pitch);
  error_pitch_prev = error_pitch;
  out.pidOutput = pitch_PID;
}
