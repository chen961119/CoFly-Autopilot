#include "control/master_controller.h"
#include "control/controller_instances.h"
#include "links/interaircraft_comm.h"

void runYawController(const ControlSample &input, bool restart, YawRateControlOutput &out) {
  controlControllers().yawRate.update(input.intent.targets, input.imu, restart, out);
}

void runRollAttitude(const ControlSample &input, const AircraftPeerState &peers,
                     bool restart, RollResult &out) {
  auto &controllers = controlControllers();
  const auto feedback = readRollFeedback(input.imu, peers);
  if (input.intent.roll == RollController::EquivalentPid) {
    controllers.equivalentRoll.updateAttitude(input, peers, feedback, restart, out.equivalent);
    return;
  }
  // 非等效模式只保留日志与地面站所需的角度、角速度测量。
  EquivalentRollController::measureRoll(feedback, false, out.equivalent.roll);
  EquivalentRollController::measureConfiguration(input.imu, peers, out.equivalent.configuration);
  if (input.intent.roll == RollController::Ibs)
    controllers.rollIbs.update(input, feedback, restart, out.ibs);
  else if (input.intent.roll == RollController::SegmentedPid)
    controllers.segmentedRoll.updateAttitude(input.intent.targets.segmentedRoll, feedback,
                                             input.imu, restart, out.segmented);
}

void runRollRate(const ControlSample &input, RollResult &out) {
  auto &controllers = controlControllers();
  if (input.intent.roll == RollController::EquivalentPid)
    controllers.equivalentRoll.updateRate(input.imu, out.equivalent);
  else if (input.intent.roll == RollController::SegmentedPid)
    controllers.segmentedRoll.updateRate(input.imu, out.segmented);
  // IBS 在 update 内已完成两级计算和分配。
}
