#include "config/aircraft_config.h"
#include "links/link_snapshots.h"
#include "sensors/sensor_processing.h"
#include "hil/hil_clock.h"
#include "mixer/command_generation.h"
#include "control/control_sample.h"
#include "control/roll_ibs/roll_ibs_feedback.h"
#include "parameters/parameter_service.h"
#include "system/device_reboot.h"
#include "tasks/shared_state.h"
#include <cstring>

namespace {
LinkReception publishedReception, controlReception;
LinkTransmission publishedTransmission;
LinkReception rx; // Owned by Links. Reset only at boot or between sessions.
} // namespace

void resetInteraircraftLinks() {
  rx = {};
  publishedReception = {};
  controlReception = {};
  publishedTransmission = LinkTransmission{};
  AircraftLinks::reset();
}

void latchInteraircraftInputs() {
  {
    SharedStateGuard guard;
    controlReception = publishedReception;
  }
  float *const attitudes[] = {att_B, att_C, att_D, att_E, att_F, att_G};
  float *const rates[] = {ang_vel_B, ang_vel_C, ang_vel_D, ang_vel_E, ang_vel_F, ang_vel_G};
  for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
    std::memcpy(attitudes[i], controlReception.peers.attitude[i], sizeof(att_B));
    rates[i][0] = controlReception.peers.rollRate[i];
    rates[i][1] = controlReception.peers.pitchRate[i];
    rates[i][2] = controlReception.peers.yawRate[i];
  }

}

bool isSensorDataFresh(bool left) {
  const unsigned side = left ? 0 : 1;
  return controlReception.received[side] &&
         interaircraftClockMs() - controlReception.receivedAtMs[side] <= AircraftSensorLink::FRESH_INTERVAL_MS;
}

LinkReceiveTimes lastLinkReceiveTimes() {
  SharedStateGuard guard;
  return {publishedReception.receivedAtMs[0], publishedReception.receivedAtMs[1],
          publishedReception.parentMs};
}

LinkFrameCounts linkFrameCounts() {
  SharedStateGuard guard;
  return AircraftLinks::counts();
}

SlaveCommand latestParentCommand() {
  SharedStateGuard guard;
  return publishedReception.parent;
}

// A board is either a state producer or a command producer, never both.
bool publishLocalImuState() {
  if (aircraftId() == 1) return false;
  LocalLinkState state{{att[0], att[1], att[2]}, {ang_vel_filtered[0], ang_vel_filtered[1], ang_vel_filtered[2]}};
  if (aircraftCount() == 3) {
    state.rollAcceleration = ang_acc[0];
    state.rollCoupling = rollKinematicCoupling(att, ang_vel_filtered);
  }
  publishLocalState(state);
  return true;
}

void publishLocalState(const LocalLinkState &local) {
  SharedStateGuard guard;
  publishedTransmission.local = local;
  ++publishedTransmission.generation;
  publishedTransmission.published = true;
}

bool publishChildCommands(uint32_t revision) {
  SharedStateGuard guard;
  if (publishedTransmission.published && publishedTransmission.commandRevision == revision)
    return false;
  publishedTransmission.commandRevision = revision;
  std::memcpy(publishedTransmission.children, slaveCommands, sizeof(slaveCommands));
  ++publishedTransmission.generation;
  publishedTransmission.published = true;
  return true;
}

#if !COFLY_BUILD_HIL
bool flightLinkWritePending() {
  if (parameterRebootRequired() || deviceRebootPending()) return false;
  return AircraftLinks::needsRetry();
}

uint8_t pollFlightLinks(AircraftPeerState &peers) {
  if (aircraftIsSingle() || !aircraftConfigurationValid() ||
      parameterRebootRequired() || deviceRebootPending()) return 0;

  return serviceFlightLinks(LinkWork::ReceiveCommand | LinkWork::SendCommand | LinkWork::SendState |
                            LinkWork::ReceiveState, peers);
}
#endif

uint8_t serviceFlightLinks(uint8_t work, AircraftPeerState &peers) {
  const uint8_t updated = AircraftLinks::receive(rx, work);
  if (updated) peers = rx.peers;
  LinkTransmission tx;
  {
    SharedStateGuard guard;
    publishedReception = rx;
    tx = publishedTransmission;
  }
  AircraftLinks::send(tx, work);
  return updated;
}

// 仅 Links 自身在发布时调用。CAN 外侧飞机先到也会更新快照，不能替代首份 B/C 数据。
uint8_t receivedLinkSides() {
  return (rx.received[0] ? LinkSide::Left : 0) | (rx.received[1] ? LinkSide::Right : 0);
}
