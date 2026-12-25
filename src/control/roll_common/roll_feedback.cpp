#include "control/roll_common/roll_feedback.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "control/control_sample.h"

RollFeedback readRollFeedback(const ImuFeedback &imu, const AircraftPeerState &peers) {
  RollFeedback feedback;
  // EquivalentRoll runs only after a new local sample and both sides have arrived.
  feedback.valid = true;
  for (int i = 0; i < aircraftCount(); ++i) {
    feedback.angle[i] = i ? peers.attitude[i - 1][0] : imu.att[0];
    feedback.rate[i] = i ? peers.rollRate[i - 1] : imu.ang_vel_filtered[0];
    if (!finiteRollValue(feedback.angle[i]) || !finiteRollValue(feedback.rate[i]))
      feedback.valid = false;
  }
  return feedback;
}
