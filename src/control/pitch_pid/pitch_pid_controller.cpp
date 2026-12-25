#include "control/pitch_pid/pitch_pid_controller.h"
#include "control/pitch_common/pitch_kinematics.h"
#include "math/units.h"
#include "parameters/control_parameters.h"

using namespace ControlParameters;

void PitchPidController::updateAttitude(float pitchTarget, const ImuFeedback &imu, bool restart) {
  const float thetaDot = pid.anglePI(pitchTarget - imu.att[1], imu.dt, Kp_pitch_angle,
                                     Ki_pitch_angle, i_limit_pitch_angle, restart);
  pid.setRateTarget(pitchBodyRateTarget(thetaDot, imu, Units::toRadians(240.0f)), B_loop_pitch);
}

void PitchPidController::updateRate(const ImuFeedback &imu, PitchPidControlOutput &out) {
  out.rateTarget = pid.target();
  out.pidOutput = pid.updateRate(imu.ang_vel_filtered[1], imu.dt,
      {Kp_pitch_rate, Ki_pitch_rate, Kd_pitch_rate, Kff_pitch_rate, i_limit_pitch_rate});
}
