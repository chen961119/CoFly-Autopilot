#include "control/roll_feedback.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "sensors/sensor_processing.h"

RollFeedback readRollFeedback() {
  const float *const attitude[] = {att, att_B, att_C, att_D, att_E, att_F, att_G};
  const float *const gyro[] = {ang_vel_filtered, ang_vel_B, ang_vel_C, ang_vel_D,
                               ang_vel_E, ang_vel_F, ang_vel_G};
  RollFeedback feedback;
  feedback.valid = aircraftIsSingle() || (isSensorDataFresh(true) && isSensorDataFresh(false));
  for (int i = 0; i < aircraftCount(); ++i) {
    feedback.angle[i] = attitude[i][0];
    feedback.rate[i] = gyro[i][0];
    if (!finiteRollValue(feedback.angle[i]) || !finiteRollValue(feedback.rate[i]))
      feedback.valid = false;
  }
  return feedback;
}
