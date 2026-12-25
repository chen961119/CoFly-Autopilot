#include "config/aircraft_config.h"
#include "config/serial_config.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "sensors/sensor_processing.h"
#include "hil/hil_clock.h"
#include "radio_comm/radio_comm.h"
#include "control/command_generation.h"
#include "control/control_sample.h"
#include "parameters/parameter_service.h"
#include "system/device_reboot.h"
#include "system/rtos_sync.h"
#include <cstring>

namespace {
struct LinkReception {
  AircraftPeerState peers;
  SlaveCommand parent;
  uint32_t receivedAtMs[2]{};
  uint32_t parentMs = 0;
  bool received[2]{};
};
struct LinkTransmission {
  LocalLinkState local;
  SlaveCommand children[CONTROL_AIRCRAFT_SLOTS]{};
  uint32_t generation = 0, commandRevision = 0;
  bool published = false;
};
LinkReception publishedReception, controlReception;
LinkTransmission publishedTransmission;
LinkReception rx; // Owned by Links. Reset only at boot or between sessions.
} // namespace

namespace CommandLinks {
AircraftCommandLink *left = nullptr;
AircraftCommandLink *right = nullptr;
}
namespace SensorLinks {
AircraftSensorLink *left = nullptr;
AircraftSensorLink *right = nullptr;
}

// 身份参数加载后，仅构造并配置该机使用的命令链。
void initializeCommandLinks() {
  rx = {};
  publishedReception = {};
  controlReception = {};
  publishedTransmission = LinkTransmission{};
  CommandLinks::left = nullptr;
  CommandLinks::right = nullptr;
  if (aircraftIsSingle() || !aircraftConfigurationValid())
    return;
  Stream *parentInput = aircraftId() == 1 ? nullptr :
      (aircraftIsLeft() ? static_cast<Stream *>(&RightLinkSerial) : &LeftLinkSerial);
  const unsigned int localAircraftLevel = aircraftId() == 1 ? 1 :
      static_cast<unsigned int>((aircraftId() - 2) / 2 + 2);
  if (aircraftId() == 1 || aircraftIsLeft()) {
    static AircraftCommandLink left;
    left.configure(&LeftLinkSerial, parentInput, localAircraftLevel);
    CommandLinks::left = &left;
  }
  if (aircraftId() == 1 || aircraftIsRight()) {
    static AircraftCommandLink right;
    right.configure(&RightLinkSerial, parentInput, localAircraftLevel);
    CommandLinks::right = &right;
  }
}

void initializeSensorLinks() {
  SensorLinks::left = nullptr;
  SensorLinks::right = nullptr;
  if (aircraftIsSingle() || !aircraftConfigurationValid())
    return;
  Stream *parentOutput = aircraftId() == 1 ? nullptr :
      (aircraftIsLeft() ? static_cast<Stream *>(&RightLinkSerial) : &LeftLinkSerial);
  if (aircraftId() == 1 || aircraftIsLeft()) {
    // A 和左侧从机使用 left；静态存储避免堆分配。
    static AircraftSensorLink left;
    left.configure(parentOutput, &LeftLinkSerial, true);
    SensorLinks::left = &left;
  }
  if (aircraftId() == 1 || aircraftIsRight()) {
    // A 和右侧从机使用 right，未走此分支不会构造该对象。
    static AircraftSensorLink right;
    right.configure(parentOutput, &RightLinkSerial, false);
    SensorLinks::right = &right;
  }
}

void latchInteraircraftInputs() {
  {
    TaskCriticalSection guard;
    controlReception = publishedReception;
  }
  float *const attitudes[] = {att_B, att_C, att_D, att_E, att_F, att_G};
  float *const rates[] = {ang_vel_B, ang_vel_C, ang_vel_D, ang_vel_E, ang_vel_F, ang_vel_G};
  for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
    std::memcpy(attitudes[i], controlReception.peers.attitude[i], sizeof(att_B));
    rates[i][0] = controlReception.peers.rollRate[i];
  }

}

bool isSensorDataFresh(bool left) {
  const unsigned side = left ? 0 : 1;
  return controlReception.received[side] &&
         interaircraftClockMs() - controlReception.receivedAtMs[side] <= AircraftSensorLink::FRESH_INTERVAL_MS;
}

LinkReceiveTimes lastLinkReceiveTimes() {
  TaskCriticalSection guard;
  return {publishedReception.receivedAtMs[0], publishedReception.receivedAtMs[1],
          publishedReception.parentMs};
}

LinkFrameCounts linkFrameCounts() {
  TaskCriticalSection guard;
  auto *left = SensorLinks::left;
  auto *right = SensorLinks::right;
  auto *l = CommandLinks::left;
  auto *r = CommandLinks::right;
  return {left ? left->receivedCount() : 0, right ? right->receivedCount() : 0,
          (l ? l->receivedCount() : 0) + (r ? r->receivedCount() : 0),
          (left ? left->sentCount() : 0) + (right ? right->sentCount() : 0),
          l ? l->sentCount() : 0, r ? r->sentCount() : 0};
}

SlaveCommand latestParentCommand() {
  TaskCriticalSection guard;
  return publishedReception.parent;
}

// A board is either a state producer or a command producer, never both.
bool publishLocalImuState() {
  if (aircraftId() == 1) return false;
  publishLocalState({{att[0], att[1], att[2]}, ang_vel_filtered[0]});
  return true;
}

void publishLocalState(const LocalLinkState &local) {
  TaskCriticalSection guard;
  publishedTransmission.local = local;
  ++publishedTransmission.generation;
  publishedTransmission.published = true;
}

bool publishChildCommands(uint32_t revision) {
  TaskCriticalSection guard;
  if (publishedTransmission.published && publishedTransmission.commandRevision == revision)
    return false;
  publishedTransmission.commandRevision = revision;
  std::memcpy(publishedTransmission.children, slaveCommands, sizeof(slaveCommands));
  ++publishedTransmission.generation;
  publishedTransmission.published = true;
  return true;
}

#if !COFLY_BUILD_HIL
uint8_t pollFlightLinks(bool collectSensors, AircraftPeerState &peers) {
  pollRadioInput();
  if (aircraftIsSingle() || !aircraftConfigurationValid() ||
      parameterRebootRequired() || deviceRebootPending()) return 0;

  return serviceFlightLinks(LinkWork::ReceiveCommand | LinkWork::SendCommand | LinkWork::SendState |
                            (collectSensors ? LinkWork::ReceiveState : 0), peers);
}
#endif

uint8_t serviceFlightLinks(uint8_t work, AircraftPeerState &peers) {
  AircraftSensorLink *const sensors[] = {SensorLinks::left, SensorLinks::right};
  AircraftCommandLink *const commands[] = {CommandLinks::left, CommandLinks::right};
  const unsigned ownSide = aircraftIsLeft() ? 0 : 1;
  uint8_t updated = 0;
  if ((work & LinkWork::ReceiveCommand) && aircraftId() != 1 && commands[ownSide]) {
    auto &link = *commands[ownSide];
    link.receiveCommandData(commandLinkDebugSetting());
    rx.parent = link.getCommandLink();
    rx.parentMs = link.lastValidCommandMs();
  }
  if (work & LinkWork::ReceiveState) {
    for (unsigned side = 0; side < 2; ++side) {
      if (!sensors[side] || !sensors[side]->receiveSensorData(rx.peers, sensorLinkDebugSetting())) continue;
      updated |= side == 0 ? EquivalentRollGate::Left : EquivalentRollGate::Right;
      rx.received[side] = true;
      rx.receivedAtMs[side] = sensors[side]->lastReceivedAtMs();
    }
    if (updated) peers = rx.peers;
  }

  if ((work & LinkWork::SendCommand) && aircraftId() != 1 && commands[ownSide])
    commands[ownSide]->forwardReceivedChildCommands();

  LinkTransmission tx;
  {
    TaskCriticalSection guard;
    publishedReception = rx;
    tx = publishedTransmission;
  }
  // A notification triggers TX. On UART backpressure the next service
  // retries only the newest unsent generation, independently on each side.
  if ((work & LinkWork::SendCommand) && tx.published && aircraftId() == 1) {
    for (unsigned side = 0; side < 2; ++side) {
      if (!commands[side] || !commands[side]->pending(tx.generation)) continue;
      bool valid = true;
      for (unsigned slot = 0; slot < 3; ++slot)
        valid &= commands[side]->setCommandLink(slot, tx.children[slot * 2 + side]);
      if (valid) commands[side]->sendPreparedChildCommands(tx.generation);
    }
  } else if ((work & LinkWork::SendState) && tx.published && aircraftId() != 1 && sensors[ownSide]) {
    sensors[ownSide]->forwardReceivedChildSensors(tx.local, rx.peers, tx.generation);
  }
  return updated;
}

// 用于地面站和屏幕显示
bool localWingRelativeAngle(float &angle) {
  if (aircraftIsSingle()) {
    angle = 0;
    return false;
  }
  if ((aircraftId() == 1)) {
    angle = att_B[0] - att[0];
    return isSensorDataFresh(true);
  } else if ((aircraftId() == 2)) {
    angle = att_D[0] - att[0];
    return isSensorDataFresh(true);
  } else if ((aircraftId() == 4)) {
    angle = att_F[0] - att[0];
    return isSensorDataFresh(true);
  } else if ((aircraftId() == 3)) {
    angle = att_E[0] - att[0];
    return isSensorDataFresh(false);
  } else if ((aircraftId() == 5)) {
    angle = att_G[0] - att[0];
    return isSensorDataFresh(false);
  } else {
    angle = 0;
    return false;
  }
}
// 固定初始化两个物理端口；翼尖也保留下级端口绑定，沿用原收发判断。
#if COFLY_BUILD_HIL
void beginInteraircraftLinks() {
  RightLinkSerial.begin(921600);
  LeftLinkSerial.begin(921600);
}
#else
void beginInteraircraftLinks() {
  // Teensyduino's default TX ring has 39 usable bytes; a command frame needs 40.
  static uint8_t leftTx[64], rightTx[64], leftRx[128], rightRx[128];
  LeftLinkSerial.addMemoryForWrite(leftTx, sizeof(leftTx));
  RightLinkSerial.addMemoryForWrite(rightTx, sizeof(rightTx));
  LeftLinkSerial.addMemoryForRead(leftRx, sizeof(leftRx));
  RightLinkSerial.addMemoryForRead(rightRx, sizeof(rightRx));
  RightLinkSerial.begin(921600);
  LeftLinkSerial.begin(921600);
}
#endif
