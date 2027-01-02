#include "links/link_snapshots.h"
#include "config/aircraft_config.h"
#include "control/control_sample.h"
#include "hil/hil_clock.h"
#if COFLY_BUILD_HIL
#include "hil/hil_can_phase.h"
#else
#include "parameters/parameter_service.h"
#include "parameters/parameter_sync.h"
#include "tasks/scheduler.h"
#endif
#include "telemetry/diagnostic_frame.h"
#include "tasks/shared_state.h"
#include <cstring>

float att_B[3], att_C[3], att_D[3], att_E[3], att_F[3], att_G[3];
float ang_vel_B[3], ang_vel_C[3], ang_vel_D[3], ang_vel_E[3], ang_vel_F[3], ang_vel_G[3];

namespace {
using CanFdDriver::Frame;
constexpr uint16_t commandBase = 0x100, stateBase = 0x180;
constexpr uint8_t pitchPresent = 0x80; // 区分显式选择 PID 与旧帧的零填充。
constexpr uint8_t noLocalDamping = 0xA1;
constexpr unsigned childCount = aircraftCount() - 1;
static_assert(childCount <= CanFdDriver::txCount && childCount <= CONTROL_AIRCRAFT_SLOTS);
static_assert(sizeof(float) == 4);
int32_t commandLinkDebug = 1, sensorLinkDebug = 0;

uint16_t filters[CanFdDriver::rxCount]{};
struct Session {
  uint32_t submitted[CanFdDriver::txCount]{};
  uint32_t commandDebugMs = 0, sensorDebugMs = 0;
  uint32_t syncSequence = 0, syncSubmittedUs = 0;
  bool active = false, retry = false;
  LinkFrameCounts counters{};
  uint32_t peerMs[CanFdDriver::txCount]{}, commandMs = 0;
  uint32_t rejectedMs = 0;
  uint8_t seen = 0;
  bool hasCommand = false, hasRejected = false;
  LinkLogTimes timestamps{};
} bus;

#if !COFLY_BUILD_HIL
constexpr uint8_t version = 0xC2, syncKind = 0x53;
constexpr uint32_t syncPeriodUs = 1000000;
void recordSync(const CanFdDriver::SyncEvent &event) {
  const auto &m = event.message;
  if (m.version != version || m.kind != syncKind || m.padding[0] || m.padding[1] ||
      !m.sequence || m.sequence == bus.timestamps.canSync.id) return;
  // FlexCAN3 按位计时，不能把普通 BRS 数据帧的 tick 直接当微秒。
  // SYNC 是 8 B 标准 ID FD 帧，全程 1 Mbit/s。只用从标识符到帧尾附近的
  // 短间隔，避免延迟采样跨入下一帧的快速数据段。16 位无符号差允许回绕。
  const uint16_t elapsed = uint16_t(event.referenceTick - event.frameTick);
  if (elapsed < 110 || elapsed > 138) return;
  bus.timestamps.canSync = {m.sequence, event.referenceUs - elapsed};
}

// 同步到期时只投递 SYNC。由 TX 完成中断再次唤醒 Links，随后取最新指令。
// 不阻塞控制线程，也不把日志时间戳是否可用作为指令发送条件。
bool syncBeforeCommands() {
  if (CanFdDriver::syncPending()) return false;
  const uint32_t now = interaircraftClockUs();
  if (bus.syncSequence && now - bus.syncSubmittedUs < syncPeriodUs) return true;
  const uint32_t next = bus.syncSequence == UINT32_MAX ? 1 : bus.syncSequence + 1;
  if (CanFdDriver::submitSync({version, syncKind, next, {}})) {
    bus.syncSequence = next;
    bus.syncSubmittedUs = now;
  }
  return false;
}
#endif

bool isFinite(float value) {
  uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7f800000u) != 0x7f800000u;
}

bool validState(const LocalLinkState &state) {
  for (float value : state.attitude) if (!isFinite(value)) return false;
  for (float value : state.rates) if (!isFinite(value)) return false;
  return true;
}

bool validCommand(const SlaveCommand &command) {
  const auto &u = command.masterContribution;
  return (command.mode == MANUAL_MODE || command.mode == STABILIZE_MODE) &&
         (!command.pitchController || command.pitchController == PitchController::PID ||
          command.pitchController == PitchController::INDI) &&
         isFinite(command.target.pitch) && isFinite(u.aileron1) && isFinite(u.aileron2) &&
         isFinite(u.throttle) && isFinite(u.rudder) && isFinite(u.elevator);
}
} // namespace

int32_t &commandLinkDebugSetting() { return commandLinkDebug; }
int32_t &sensorLinkDebugSetting() { return sensorLinkDebug; }
LinkLogTimes lastLinkLogTimes() { return bus.timestamps; }

CanDisplayStatus canDisplayStatus() {
  // Links is the sole writer. HMI runs at a lower priority on the same core.
  SharedStateGuard guard;
  const uint32_t now = interaircraftClockMs();
  CanDisplayStatus status{0, bus.hasCommand ? now - bus.commandMs : UINT32_MAX,
                          bus.hasRejected && now - bus.rejectedMs <= AircraftSensorLink::FRESH_INTERVAL_MS};
  for (unsigned i = 0; i < childCount; ++i)
    if ((bus.seen & (1u << i)) && now - bus.peerMs[i] <= AircraftSensorLink::FRESH_INTERVAL_MS)
      ++status.fresh;
  return status;
}

bool AircraftCommandLink::setCommandLink(unsigned slot, const SlaveCommand &command, Frame &frame) {
  if (slot >= childCount || !validCommand(command)) return false;
  const auto &u = command.masterContribution;
  const uint8_t pitch = command.pitchController ? pitchPresent | uint8_t(*command.pitchController) : 0;
  const uint8_t damping = aircraftCount() == 3 && command.mode == STABILIZE_MODE &&
      command.suppressRollDamping ? noLocalDamping : 0;
  const CommandPayload payload{uint8_t(command.mode),
      {u.aileron1, u.aileron2, u.throttle, u.rudder, u.elevator}, command.target.pitch, pitch, damping, {}};
  frame.id = commandBase + slot + 2;
  frame.length = sizeof(payload);
  std::memcpy(frame.data, &payload, sizeof(payload));
  return true;
}

bool AircraftCommandLink::getCommandLink(const Frame &frame, SlaveCommand &command) {
  if (aircraftId() == 1 || frame.id != commandBase + aircraftId() ||
      frame.length != sizeof(CommandPayload)) return false;
  CommandPayload payload;
  std::memcpy(&payload, frame.data, sizeof(payload));
  if (payload.controlMode > STABILIZE_MODE) return false;
  if (payload.damping && (aircraftCount() != 3 || payload.controlMode != STABILIZE_MODE ||
                          payload.damping != noLocalDamping)) return false;
  for (auto byte : payload.padding) if (byte) return false;
  // 线上 float 从字节 1 开始，先复制到对齐的局部数组。
  float u[5];
  std::memcpy(u, payload.controlOutputs, sizeof(u));
  SlaveCommand decoded{FlightMode(payload.controlMode), {payload.pitchAngle},
                       {u[0], u[1], u[4], u[2], u[3]}, {}, payload.damping == noLocalDamping};
  if (payload.pitchController) {
    if (!(payload.pitchController & pitchPresent)) return false;
    decoded.pitchController = PitchController(payload.pitchController & ~pitchPresent);
  }
  if (!validCommand(decoded)) return false;
  command = decoded;
  return true;
}

bool AircraftSensorLink::setSensorLink(const LocalLinkState &local, Frame &frame) {
  if (!validState(local)) return false;
  const SensorPayload payload{local.attitude[0], local.attitude[1], local.attitude[2],
                              local.rates[0], local.rates[1], local.rates[2],
                              local.rollAcceleration, local.rollCoupling};
  frame.id = stateBase + aircraftId();
  // 附加反馈不可用时只发送基础姿态，主机可继续使用 PID，但不能沿用旧的 IBS 数据。
  frame.length = isFinite(local.rollAcceleration) && isFinite(local.rollCoupling) ? STATE_BYTES : 24;
  std::memcpy(frame.data, &payload, frame.length);
  return true;
}

bool AircraftSensorLink::getSensorLink(unsigned slot, const Frame &frame, AircraftPeerState &peers) {
  if (slot >= childCount || frame.id != stateBase + slot + 2 ||
      (frame.length != 24 && frame.length != STATE_BYTES)) return false;
  SensorPayload payload{};
  std::memcpy(&payload, frame.data, frame.length);
  const LocalLinkState state{{payload.roll, payload.pitch, payload.yaw}, {payload.p, payload.q, payload.r}};
  if (!validState(state) || !isFinite(payload.rollAcceleration) || !isFinite(payload.rollCoupling)) return false;
  std::memcpy(peers.attitude[slot], state.attitude, sizeof(state.attitude));
  peers.rollRate[slot] = payload.p;
  peers.pitchRate[slot] = payload.q;
  peers.yawRate[slot] = payload.r;
  if (aircraftCount() == 3) {
    peers.dynamics[slot] = {payload.rollAcceleration, payload.rollCoupling,
                            interaircraftClockUs(), frame.length == sizeof(payload)};
  }
  return true;
}

namespace {
bool acceptCommand(LinkReception &rx, const Frame &frame) {
  if (!AircraftCommandLink::getCommandLink(frame, rx.parent)) return false;
  rx.parentMs = interaircraftClockMs();
  bus.commandMs = rx.parentMs;
  bus.hasCommand = true;
  ++bus.counters.parentRx;
  (aircraftIsLeft() ? bus.timestamps.right : bus.timestamps.left).localReceiveUs = interaircraftClockUs();
  if (commandLinkDebugSetting() && rx.parentMs - bus.commandDebugMs >= 100) {
    bus.commandDebugMs = rx.parentMs;
    const auto &u = rx.parent.masterContribution;
    DiagnosticFrame out;
    out.printf("CAN FD A -> %s mode:%u pitchCtl:%d pitch:%.3f L/R/T/Rud/E:%.4f %.4f %.4f %.4f %.4f\n",
               aircraftName(), unsigned(rx.parent.mode),
               rx.parent.pitchController ? int(*rx.parent.pitchController) : -1, rx.parent.target.pitch,
               u.aileron1, u.aileron2, u.throttle, u.rudder, u.elevator);
    out.send();
  }
  return true;
}

uint8_t acceptState(LinkReception &rx, unsigned slot, const Frame &frame) {
  if (!AircraftSensorLink::getSensorLink(slot, frame, rx.peers)) return 0;
  const unsigned side = slot % 2;
  ++(side ? bus.counters.rightRx : bus.counters.leftRx);
  const uint32_t now = interaircraftClockMs();
  bus.peerMs[slot] = now;
  bus.seen |= 1u << slot;
  // 地面站的左右状态时标仍对应紧邻下游。外侧更新不刷新 B/C 的有效时间。
  const bool adjacent = aircraftId() == 1 ? slot < 2 : slot == unsigned(aircraftId());
  if (adjacent) {
    rx.received[side] = true;
    rx.receivedAtMs[side] = now;
    (side ? bus.timestamps.right : bus.timestamps.left).localReceiveUs = interaircraftClockUs();
  }
  if (sensorLinkDebugSetting() && now - bus.sensorDebugMs >= 100) {
    bus.sensorDebugMs = now;
    DiagnosticFrame out;
    const auto &angles = rx.peers.attitude[slot];
    out.printf("CAN FD %c roll/pitch/yaw/p/q/r:%.3f %.3f %.3f %.3f %.3f %.3f\n",
               'B' + slot, angles[0], angles[1], angles[2], rx.peers.rollRate[slot],
               rx.peers.pitchRate[slot], rx.peers.yawRate[slot]);
    out.send();
  }
  return side ? LinkSide::Right : LinkSide::Left;
}
} // namespace

bool beginInteraircraftLinks() {
  std::memset(filters, 0, sizeof(filters));
  bus.active = false;
  if (!aircraftConfigurationValid() || aircraftIsSingle()) return true;
  if (aircraftId() != 1) filters[0] = commandBase + aircraftId();
  for (int id = 2; id <= aircraftCount(); ++id)
    if (id != aircraftId()) filters[id - 1] = stateBase + id;
#if !COFLY_BUILD_HIL && COFLY_AIRCRAFT_COUNT == 3
  // Three-aircraft builds leave MB3..5 free. One exact RX filter per other board.
  for (int id = 1; id <= 3; ++id)
    if (id != aircraftId()) filters[id+2] = ParameterSync::canBase + id;
#endif
  bus.active = CanFdDriver::begin(filters, aircraftId() == 1);
  return bus.active;
}

namespace AircraftLinks {
void reset() {
  // HIL 新会话清空软件状态，已配置的硬件邮箱和身份保持不变。
  const bool active = bus.active;
  bus = {};
  bus.active = active;
}

uint8_t receive(LinkReception &rx, uint8_t work) {
  if (!bus.active || !(work & (LinkWork::ReceiveCommand | LinkWork::ReceiveState))) return 0;
#if !COFLY_BUILD_HIL
  CanFdDriver::SyncEvent sync;
  if (CanFdDriver::beginRead(sync)) recordSync(sync);
  bool commandReceived = false;
#endif
  uint8_t updated = 0;
  for (unsigned mb = 0; mb < CanFdDriver::rxCount; ++mb) {
    if (!filters[mb] || !(work & (mb ? LinkWork::ReceiveState : LinkWork::ReceiveCommand))) continue;
    Frame frame;
    if (!CanFdDriver::take(mb, frame)) continue;
#if !COFLY_BUILD_HIL && COFLY_AIRCRAFT_COUNT == 3
    if (mb >= 3) {
      if (frame.id == filters[mb] && frame.length == sizeof(ParameterSync::Packet)) {
        ParameterSync::Packet packet;
        std::memcpy(&packet, frame.data, sizeof(packet));
        if (ParameterSync::bus.accept(packet)) notifyParameterTask();
      }
      continue; // Parameter traffic must never refresh flight data timestamps.
    }
#endif
    bool accepted = false;
    if (frame.id == filters[mb]) {
      if (mb == 0) accepted = acceptCommand(rx, frame);
      else {
        const auto side = acceptState(rx, mb - 1, frame);
        updated |= side;
        accepted = side != 0;
      }
    }
    // Invalid traffic is diagnostic only. Never refresh the valid sample or its timestamp.
    if (!accepted && frame.id == filters[mb] && (mb == 0 || aircraftId() == 1)) {
      bus.hasRejected = true;
      bus.rejectedMs = interaircraftClockMs();
    }
#if COFLY_BUILD_HIL
    Hil::recordCanFrame(false, mb ? mb - 1 : aircraftId() - 2, frame, accepted);
#else
    if (mb == 0) commandReceived = accepted;
#endif
  }
  CanFdDriver::resume();
#if !COFLY_BUILD_HIL
  if (commandReceived && rx.parent.pitchController)
    requestPitchControllerSync(int32_t(*rx.parent.pitchController));
#endif
  return updated;
}

void send(const LinkTransmission &tx, uint8_t work) {
  const bool master = aircraftId() == 1;
  if (!bus.active || !(work & (master ? LinkWork::SendCommand : LinkWork::SendState))) return;
  bus.retry = false;
#if !COFLY_BUILD_HIL
  if (master && !syncBeforeCommands()) {
    bus.retry = tx.published;
    return;
  }
#endif
  for (unsigned slot = 0; tx.published && slot < (master ? childCount : 1u); ++slot) {
    if (bus.submitted[slot] == tx.generation) continue;
    Frame frame{};
    const bool valid = master ? AircraftCommandLink::setCommandLink(slot, tx.children[slot], frame)
                              : AircraftSensorLink::setSensorLink(tx.local, frame);
    if (!valid) continue;
    const auto sentUs = interaircraftClockUs();
    const bool submitted = CanFdDriver::submit(slot, frame);
#if COFLY_BUILD_HIL
    Hil::recordCanFrame(true, master ? slot : aircraftId() - 2, frame, submitted);
#endif
    if (!submitted) {
      bus.retry = true;
      continue;
    }
    bus.submitted[slot] = tx.generation;
    if (master) {
      // 计数按侧汇总全部提交，链路时标仍只对应紧邻的 B/C。
      ++(slot % 2 ? bus.counters.rightTx : bus.counters.leftTx);
      if (slot == 0) bus.timestamps.left.localSendUs = sentUs;
      if (slot == 1) bus.timestamps.right.localSendUs = sentUs;
    } else {
      ++bus.counters.stateTx;
      (aircraftIsLeft() ? bus.timestamps.right : bus.timestamps.left).localSendUs = sentUs;
    }
  }
#if !COFLY_BUILD_HIL && COFLY_AIRCRAFT_COUNT == 3
  // MB12 is separate from both flight traffic and the 1 Hz clock exchange.
  auto &mail = ParameterSync::bus;
  if (mail.pending && !bus.retry) {
    Frame frame{};
    frame.id = ParameterSync::canBase + aircraftId();
    frame.length = sizeof(mail.tx);
    std::memcpy(frame.data, &mail.tx, frame.length);
    if (CanFdDriver::submit(5, frame)) {
      mail.pending = false;
      notifyParameterTask(); // Drain further edits without a periodic wake-up.
    } else bus.retry = true;
  }
#endif
}

bool needsRetry() { return bus.retry; }
LinkFrameCounts counts() { return bus.counters; }
} // namespace AircraftLinks
