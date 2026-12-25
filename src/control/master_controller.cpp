#include "control/master_controller.h"
#include "control/controller_instances.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "control/control_modes.h"
#include "sensors/sensor_processing.h"

void runYawController(const ControlSample &input, bool changed, YawRateControlOutput &out) {
  auto &yaw = controlControllers().yawRate;
  const auto &targets = input.intent.targets;
  yaw.prepare(changed);
  yaw.update(targets.yawRate, targets.roll, targets.pitch, isStabilizedMode(input.intent.mode), input.imu, out);
}

void runEquivalentRollController(const ControlSample &input, const AircraftPeerState &peers,
                       bool changed, EquivalentRollResult &out) {
  auto &controllers = controlControllers();
  const auto &intent = input.intent;
  const bool enabled = isStabilizedMode(intent.mode);
  const bool segmented = enabled && intent.segmented;
  const bool rollChanged = segmented != out.segmented.selected;
  const auto feedback = readRollFeedback(input.imu, peers);
  controllers.equivalentRoll.update(input, peers, feedback, changed, segmented, rollChanged, out);
  controllers.segmentedRoll.update(intent.targets.segmentedRoll, segmented,
                                   changed || rollChanged, feedback, input.imu, out.segmented);
}

ThrottleControlOutput runAirspeedController(const ControlSample &input, const AirspeedSample &sample, float sampleDt) {
  auto &throttle = controlControllers().throttle;
  const float stick = input.intent.targets.throttle;
  const bool enabled = isStabilizedMode(input.intent.mode);
  throttle.update(stick, sample.value, sample.valid, enabled, sampleDt);
  return throttle.select(stick, sample.valid, enabled);
}
