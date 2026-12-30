#include "control/master_controller.h"
#include "control/controller_instances.h"
#include "links/interaircraft_comm.h"

void runYawController(const ControlSample &input, bool restart, YawRateControlOutput &out) {
  controlControllers().yawRate.update(input.intent.targets, input.imu, restart, out);
}

void runRollAttitude(const ControlSample &input, const AircraftPeerState &peers,
                     bool restart, EquivalentRollResult &out) {
  auto &controllers = controlControllers();
  const auto feedback = readRollFeedback(input.imu, peers);
  controllers.equivalentRoll.updateAttitude(input, peers, feedback, restart, out);
  if (input.intent.roll == RollController::Ibs)
    controllers.rollIbs.update(input, feedback, restart, out.ibs);
  else if (input.intent.roll == RollController::SegmentedPid)
    controllers.segmentedRoll.updateAttitude(input.intent.targets.segmentedRoll, feedback,
                                             input.imu, restart, out.segmented);
}

void runRollRate(const ImuFeedback &imu, bool restartConfiguration, EquivalentRollResult &out) {
  auto &controllers = controlControllers();
  controllers.equivalentRoll.updateRate(imu, restartConfiguration, out);
  controllers.segmentedRoll.updateRate(imu, out.segmented);
}
