// Exercise the production Links task, control input freeze and wire format.
// Replace only CAN3 mailbox I/O. No hardware timing or arbitration is simulated.
#include "config/aircraft_config.h"
#include "control/control_pipeline.h"
#include "control/control_snapshots.h"
#include "links/interaircraft_comm.h"
#include "links/can_fd_driver.h"
#include "mixer/command_generation.h"
#include "parameters/control_parameters.h"
#include "parameters/parameter_service.h"
#include "parameters/parameter_sync.h"
#include "tasks/flight_tasks.h"
#include <Arduino.h>
#include <cassert>
#include <cstring>
#include <FreeRTOS.h>
#include <cstdio>
#include <limits>

using CanFdDriver::Frame;
void notifyParameterTask() {}
static int32_t requestedPitch = -1;
void requestPitchControllerSync(int32_t value) {
  assert(aircraftId() >= 2 && !criticalDepth);
  requestedPitch = value;
}

namespace CanFdDriver {
uint16_t filters[rxCount]{};
Frame incoming[rxCount]{}, outgoing[txCount]{};
unsigned sends[txCount]{};
bool busy[txCount]{};
SyncEvent event{};
SyncMessage sent{};
bool pending, syncBusy, inFlight, master;
bool automaticCompletion = true;
bool syncPending() { return inFlight || pending; }
unsigned syncSends;
bool begin(const uint16_t (&ids)[rxCount], bool isMaster) {
  pending = syncBusy = inFlight = false;
  syncSends = 0;
  master = isMaster;
  std::memcpy(filters, ids, sizeof(ids));
  return true;
}
bool beginRead(SyncEvent &sync) {
  assert(!criticalDepth);
  if (!pending) return false;
  inFlight = false;
  sync = event;
  pending = false;
  return true;
}
bool submitSync(const SyncMessage &sync) {
  assert(master && !criticalDepth);
  if (syncBusy) return false;
  inFlight = true;
  sent = sync;
  if (automaticCompletion) {
    event = {sent, nowUs + 125, 625, 500};
    pending = true;
  }
  ++syncSends;
  return true;
}
bool take(unsigned index, Frame &f) {
  assert(!criticalDepth && index < rxCount);
  if (!incoming[index].id) return false;
  f = incoming[index];
  incoming[index] = {};
  return true;
}
void resume() {}
bool submit(unsigned index, const Frame &f) {
  assert(!criticalDepth && index < txCount);
  assert(!master || !syncPending());
  if (busy[index]) return false;
  outgoing[index] = f;
  ++sends[index];
  return true;
}
}

namespace {
AircraftPeerState peers;
void start(int id) {
  using namespace CanFdDriver;
  automaticCompletion = false; // Individual bus tests drive TX completion explicitly.
  aircraftIdParameter = id;
  activateAircraftConfiguration();
  resetInteraircraftLinks();
  resetControlPipeline();
  requestedPitch = -1;
  peers = {};
  for (auto &mb : incoming) mb = {};
  for (auto &mb : outgoing) mb = {};
  for (auto &filter : filters) filter = 0;
  for (auto &count : sends) count = 0;
  for (auto &blocked : busy) blocked = false;
  assert(beginInteraircraftLinks());
  nowUs += 2000;
}

bool near(float a, float b) { return std::fabs(a - b) < 1e-6f; }
ControlSnapshots::Inputs imu() {
  ControlSnapshots::Inputs input;
  nowUs += 2000;
  const auto work = publishImuWork(1, nowUs);
  assert(ControlSnapshots::take(work, input));
  return input;
}

void checkStates() {
  using namespace CanFdDriver;
  Frame state[8]{};
  for (int id = 2; id <= aircraftCount(); ++id) {
    start(id);
    assert(!filters[id-1]);
    assert(filters[0] == 0x100 + id);
    busy[0] = true;
    publishLocalState({{.8f, 0, 0}, {.2f, 0, 0}});
    FlightTasks::links(peers);
    assert(flightLinkWritePending() && !sends[0]);
    busy[0] = false;
    publishLocalState({{.1f * id, -.25f, .12f}, {-.3f * id, .1234567f, -.654321f}, .5f * id, -.015f * id});
    FlightTasks::links(peers);
    FlightTasks::links(peers);
    assert(!flightLinkWritePending() && sends[0] == 1 && !sends[1]);
    state[id] = outgoing[0];
    assert(state[id].length == (aircraftCount() == 3 ? 32 : 24) && state[id].id == 0x180 + id);
  }
  start(1);
  assert(!filters[0]);
  // A receives the outermost boards first, including both sides on one wake.
  for (int id = 4; id <= aircraftCount(); ++id) incoming[id-1] = state[id];
  FlightTasks::links(peers);
  assert(canDisplayStatus().fresh == aircraftCount()-3);
  auto snapshot = imu();
  assert(!snapshot.rollReady() && !snapshot.sides);
  for (int id = 4; id <= aircraftCount(); ++id)
    assert(near(snapshot.sample.peers.attitude[id-2][0], .1f * id));
  incoming[1] = state[2];
  FlightTasks::links(peers);
  assert(canDisplayStatus().fresh == aircraftCount()-2);
  assert(imu().sides == LinkSide::Left);
  const auto work = publishImuWork(2, nowUs + 2000);
  incoming[2] = state[3];
  FlightTasks::links(peers);
  assert(canDisplayStatus().fresh == aircraftCount()-1);
  ControlSnapshots::Inputs frozen;
  assert(ControlSnapshots::take(work, frozen) && !frozen.rollReady());
  assert(!ControlSnapshots::take(work, frozen));
  snapshot = imu();
  assert(snapshot.rollReady());
  for (int id = 2; id <= aircraftCount(); ++id) {
    const auto &s = snapshot.sample.peers;
    assert(near(s.attitude[id-2][0], .1f * id) && near(s.attitude[id-2][1], -.25f));
    if (aircraftCount() == 3) {
      const auto &d = s.dynamics[id-2];
      assert(d.valid && near(d.acceleration, .5f * id) && near(d.coupling, -.015f * id));
      auto legacy = state[id];
      legacy.length = 24;
      auto previous = s;
      assert(AircraftSensorLink::getSensorLink(id-2, legacy, previous));
      assert(!previous.dynamics[id-2].valid && near(previous.rollRate[id-2], -.3f * id));
    }
    assert(s.pitchRate[id-2] == .1234567f && s.yawRate[id-2] == -.654321f);
    assert(near(s.attitude[id-2][2], .12f) && near(s.rollRate[id-2], -.3f * id));
  }
  latchInteraircraftInputs();
  assert(ang_vel_B[1] == .1234567f && ang_vel_B[2] == -.654321f);
  const auto last = lastLinkReceiveTimes();
  nowUs += 2000;
  const uint32_t nan = 0x7fc00001;
  for (int fault = 0; fault < (aircraftCount() == 3 ? 10 : 8); ++fault) {
    auto f = state[2];
    if (fault == 0) f.id++;
    else if (fault == 1) f.length = 16;
    else std::memcpy(f.data + 4 * (fault-2), &nan, 4);
    incoming[1] = f;
    FlightTasks::links(peers);
    assert(near(imu().sample.peers.attitude[0][0], .2f));
    assert(lastLinkReceiveTimes().leftMs == last.leftMs);
  }
  const int id = aircraftCount() - 1;
  incoming[id-1] = state[id];
  const float angle = .04212345f;
  std::memcpy(incoming[id-1].data, &angle, sizeof(angle));
  FlightTasks::links(peers);
  snapshot = imu();
  assert(snapshot.sample.peers.attitude[id-2][0] == angle);
  if (id != 2) assert(near(snapshot.sample.peers.attitude[0][0], .2f));
  assert(linkFrameCounts().leftRx == uint32_t((aircraftCount()-1)/2 + 1));
  assert(!sends[0] && !sends[1]);
  assert(canDisplayStatus().fresh == aircraftCount()-1);
  nowUs += 1001000;
  assert(canDisplayStatus().fresh == 0 && !canDisplayStatus().invalid);
  incoming[1] = state[2];
  incoming[2] = state[3];
  incoming[2].length = 0;
  FlightTasks::links(peers);
  assert(canDisplayStatus().fresh == 1 && canDisplayStatus().invalid);
  // B 也能收到其他飞机，只有紧邻下游 D 能刷新其左侧链路时间。
  start(2);
  incoming[2] = state[3];
  FlightTasks::links(peers);
  assert(canDisplayStatus().commandAgeMs == UINT32_MAX && !canDisplayStatus().invalid);
  assert(near(imu().sample.peers.attitude[1][0], .3f));
  assert(!lastLinkReceiveTimes().leftMs && !lastLinkReceiveTimes().rightMs);
  if (aircraftCount() >= 5) {
    incoming[3] = state[4];
    FlightTasks::links(peers);
    assert(lastLinkReceiveTimes().leftMs == millis() && !lastLinkReceiveTimes().rightMs);
    assert(!sends[0] && !sends[1]);
  }
}

void checkCommands() {
  using namespace CanFdDriver;
  const unsigned children = aircraftCount() - 1;
  start(1);
  for (int id = 2; id <= aircraftCount(); ++id) {
    auto &c = slaveCommands[id-2];
    c.mode = STABILIZE_MODE;
    c.pitchController = PitchController::INDI;
    c.target.pitch = -.05012345f * id;
    c.masterContribution = {id * .125f, -.5f, .125f, .75f, -.25f};
  }
  assert(publishChildCommands(1));
  // C 忙时 B 和所有外侧飞机照常发送，重试时不重复发给它们。
  busy[1] = true;
  FlightTasks::links(peers);
  assert(syncSends == 1 && inFlight);
  event = {sent, nowUs + 130, 512, 382};
  pending = true;
  FlightTasks::links(peers);
  assert(flightLinkWritePending());
  for (unsigned i = 0; i < txCount; ++i)
    assert(sends[i] == unsigned(i < children && i != 1));
  assert(lastLinkLogTimes().left.localSendUs == nowUs && !lastLinkLogTimes().right.localSendUs);
  const auto firstUs = nowUs;
  nowUs += 1000;
  busy[1] = false;
  FlightTasks::links(peers);
  FlightTasks::links(peers);
  assert(!flightLinkWritePending());
  assert(lastLinkLogTimes().left.localSendUs == firstUs && lastLinkLogTimes().right.localSendUs == nowUs);
  assert(linkFrameCounts().leftTx == children / 2 && linkFrameCounts().rightTx == children / 2);
  Frame frames[txCount]{};
  for (unsigned i = 0; i < txCount; ++i) {
    assert(sends[i] == unsigned(i < children));
    if (i >= children) continue;
    const auto &f = outgoing[i];
    assert(f.id == 0x102 + i && f.length == 32);
    assert(f.data[0] == STABILIZE_MODE);
    const float expected[] = {(i+2)*.125f, -.5f, .75f, -.25f, .125f, -.05012345f * (i+2)};
    assert(!std::memcmp(f.data+1, expected, sizeof(expected)));
    assert(f.data[25] == 0x81);
    for (unsigned j = 26; j < 32; ++j) assert(!f.data[j]);
    frames[i] = f;
  }
  // B 的无效值不影响其余飞机。最后一架持续忙时只重试最新版本。
  slaveCommands[0].target.pitch = std::numeric_limits<float>::quiet_NaN();
  assert(publishChildCommands(2));
  FlightTasks::links(peers);
  assert(sends[0] == 1 && !flightLinkWritePending());
  for (unsigned i = 1; i < children; ++i) assert(sends[i] == 2);
  const unsigned last = children - 1;
  busy[last] = true;
  slaveCommands[0].target.pitch = 0;
  assert(publishChildCommands(3));
  FlightTasks::links(peers);
  assert(flightLinkWritePending() && sends[last] == 2);
  slaveCommands[last].mode = MANUAL_MODE;
  assert(publishChildCommands(4));
  FlightTasks::links(peers);
  assert(flightLinkWritePending() && sends[last] == 2);
  busy[last] = false;
  FlightTasks::links(peers);
  assert(!flightLinkWritePending() && sends[last] == 3 && outgoing[last].data[0] == MANUAL_MODE);
  for (int id = 2; id <= aircraftCount(); ++id) {
    start(id);
    const auto &f = frames[id-2];
    ControlParameters::pitch_controller = 0;
    assert(imu().sample.intent.pitch == PitchController::PID && requestedPitch == -1);
    incoming[0] = f;
    FlightTasks::links(peers);
    const auto command = latestParentCommand();
    assert(canDisplayStatus().commandAgeMs == 0);
    assert(command.mode == STABILIZE_MODE && command.target.pitch == -.05012345f * id);
    assert(command.pitchController == PitchController::INDI && requestedPitch == 1);
    const auto indi = imu().sample;
    assert(indi.intent.pitch == PitchController::INDI);
    requestedPitch = -1;
    const auto &u = command.masterContribution;
    assert(u.aileron1 == id * .125f && u.aileron2 == -.5f && u.throttle == .75f);
    assert(u.rudder == -.25f && u.elevator == .125f);
    const auto received = lastLinkReceiveTimes().parentMs;
    nowUs += 2000;
    for (unsigned i = 0; i < children; ++i) {
      if (frames[i].id == f.id) continue;
      incoming[0] = frames[i];
      FlightTasks::links(peers);
    }
    for (int fault = 0; fault < 14; ++fault) {
      incoming[0] = f;
      if (fault == 0) incoming[0].data[0] = 2;
      if (fault == 1) incoming[0].data[25] = 2;
      if (fault == 2) incoming[0].length = 16;
      if (fault == 3) incoming[0].length = 20;
      if (fault == 4) incoming[0].id = 0x100;
      if (fault == 5) incoming[0].id = 0x101;
      if (fault == 12) incoming[0].data[25] = 0x82;
      if (fault == 13) incoming[0].data[26] = 1;
      if (fault >= 6 && fault < 12) {
        const uint32_t inf = 0x7f800000;
        std::memcpy(incoming[0].data + 1 + (fault-6)*4, &inf, 4);
      }
      FlightTasks::links(peers);
    }
    assert(linkFrameCounts().parentRx == 1 && lastLinkReceiveTimes().parentMs == received);
    assert(canDisplayStatus().commandAgeMs == 4 && canDisplayStatus().invalid);
    assert(near(latestParentCommand().target.pitch, command.target.pitch));
    assert(requestedPitch == -1 && imu().sample.pitchEpoch == indi.pitchEpoch);
    // 旧版 A 的零填充不能误触发 PID，也不能写参数。
    ControlParameters::pitch_controller = 1;
    incoming[0] = f;
    incoming[0].data[25] = 0;
    FlightTasks::links(peers);
    assert(!latestParentCommand().pitchController && requestedPitch == -1);
    assert(imu().sample.intent.pitch == PitchController::INDI);
    auto pid = command;
    pid.pitchController = PitchController::PID;
    assert(AircraftCommandLink::setCommandLink(id-2, pid, incoming[0]));
    assert(incoming[0].data[25] == 0x80);
    FlightTasks::links(peers);
    const auto switched = imu().sample;
    assert(requestedPitch == 0 && switched.intent.pitch == PitchController::PID);
    assert(switched.pitchEpoch == indi.pitchEpoch + 1 && switched.rollEpoch == indi.rollEpoch);
    pid.mode = MANUAL_MODE;
    pid.pitchController = PitchController::INDI;
    assert(AircraftCommandLink::setCommandLink(id-2, pid, incoming[0]));
    FlightTasks::links(peers);
    assert(requestedPitch == 1 && imu().sample.intent.mode == MANUAL_MODE);
    for (auto count : sends) assert(!count);
  }
}

void checkSyncBeforeCommands() {
  using namespace CanFdDriver;
  start(1);
  assert(publishChildCommands(1));
  syncBusy = true;
  FlightTasks::links(peers);
  assert(flightLinkWritePending() && !syncSends && !sends[0]);
  syncBusy = false;
  FlightTasks::links(peers);
  assert(syncSends == 1 && inFlight && flightLinkWritePending());
  slaveCommands[0].target.pitch = .06789123f;
  assert(publishChildCommands(2));
  FlightTasks::links(peers);
  for (auto count : sends) assert(!count);
  // TX 完成但中断时标无效，仍允许发最新命令。
  inFlight = false;
  FlightTasks::links(peers);
  FlightTasks::links(peers);
  assert(!flightLinkWritePending() && syncSends == 1);
  for (int i=0; i<aircraftCount()-1; ++i) assert(sends[i] == 1);
  assert(!std::memcmp(outgoing[0].data+21, &slaveCommands[0].target.pitch, 4));
  nowUs += 1000000;
  assert(publishChildCommands(3));
  FlightTasks::links(peers);
  assert(syncSends == 2 && inFlight && flightLinkWritePending());
  for (int i=0; i<aircraftCount()-1; ++i) assert(sends[i] == 1);
  pending = true;
  event = {sent, nowUs + 130, 512, 382};
  FlightTasks::links(peers);
  assert(lastLinkLogTimes().canSync.id == 2 && !flightLinkWritePending());
  for (int i=0; i<aircraftCount()-1; ++i) assert(sends[i] == 2);
}

void checkClockSync() {
  using namespace CanFdDriver;
  start(1);
  assert(master);
  syncBusy = true;
  FlightTasks::links(peers);
  assert(!syncSends && !flightLinkWritePending());
  syncBusy = false;
  FlightTasks::links(peers);
  assert(syncSends == 1 && sent.sequence == 1 && sent.version == 0xc2 && sent.kind == 0x53 && !sent.padding[0] && !sent.padding[1]);
  assert(!lastLinkLogTimes().canSync.id); // 入队时未必取得总线
  const SyncMessage first = sent;
  // 真实 TX 发生在仲裁后。16 位计数器跨过 0，任务又延迟 3 ms 才被调度。
  const uint32_t txUs = nowUs + 321;
  event = {first, txUs + 130, 94, 65500};
  pending = true;
  nowUs += 3000;
  FlightTasks::links(peers);
  assert(lastLinkLogTimes().canSync.id == 1 && lastLinkLogTimes().canSync.localUs == txUs);
  assert(!sends[0] && !sends[1] && !receivedLinkSides());
  nowUs += 996999;
  FlightTasks::links(peers);
  assert(syncSends == 1);
  ++nowUs;
  FlightTasks::links(peers);
  assert(syncSends == 2 && sent.sequence == 2);
  const SyncMessage second = sent;
  for (int id = 2; id <= aircraftCount(); ++id) {
    start(id);
    assert(!master);
    // 从机的 micros 在帧到达后回绕，恢复的本机时刻仍在回绕前。
    event = {first, 34, 512, 382};
    pending = true;
    FlightTasks::links(peers);
    const auto stamp = lastLinkLogTimes().canSync;
    assert(stamp.id == 1 && stamp.localUs == uint32_t(34 - 130));
    for (int fault = 0; fault < 8; ++fault) {
      event = {second, 888, 500, 371};
      if (fault == 0) event.message.padding[0] = 2;
      if (fault == 1) event.message.padding[1]++;
      if (fault == 2) event.message.version++;
      if (fault == 3) event.message.kind++;
      if (fault == 4) event.referenceTick = 2000;
      if (fault == 5) event.referenceTick = 372;
      if (fault == 6) event.message.sequence = 0;
      if (fault == 7) event.message = first;
      pending = true;
      FlightTasks::links(peers);
      assert(lastLinkLogTimes().canSync.id == 1 && lastLinkLogTimes().canSync.localUs == stamp.localUs);
    }
    nowUs += 1000000;
    event = {second, 1000034, 512, 382};
    pending = true;
    FlightTasks::links(peers);
    assert(lastLinkLogTimes().canSync.id == 2 && lastLinkLogTimes().canSync.localUs == 999904);
    ControlSnapshots::Inputs inputs;
    assert(!ControlSnapshots::take(ControlWork::Stabilize, inputs));
    assert(!ControlSnapshots::take(ControlWork::Manual, inputs));
    assert(!linkFrameCounts().parentRx && !receivedLinkSides() && !syncSends);
    assert(!sends[0] && !sends[1] && !flightLinkWritePending());
  }
}
}

int runCanFd() {
  start(0);
  for (auto id : CanFdDriver::filters) assert(!id);
  if (aircraftIsSingle()) {
    start(1);
    for (auto id : CanFdDriver::filters) assert(!id);
  } else {
    checkStates();
    checkCommands();
    checkClockSync();
    checkSyncBeforeCommands();
#if COFLY_AIRCRAFT_COUNT == 3
    using namespace CanFdDriver;
    for (unsigned here = 1; here <= 3; ++here) {
      start(here);
      automaticCompletion = true;
      for (unsigned other = 1; other <= 3; ++other) {
        if (other == here) continue;
        Frame &f = incoming[other+2];
        f.id = ParameterSync::canBase + other;
        assert(filters[other+2] == f.id);
        ParameterSync::Packet message{77,42};
        f.length = sizeof(message);
        memcpy(f.data,&message,sizeof(message));
        FlightTasks::links(peers);
        ParameterSync::Packet received{};
        assert(ParameterSync::bus.take(received) && received.key == 77 && received.bits == 42);
        assert(!receivedLinkSides() && !linkFrameCounts().parentRx);
        f.length = 24; // Reject old peer-list frames, even with the same CAN ID.
        FlightTasks::links(peers);
        assert(!ParameterSync::bus.take(received));
      }
      ParameterSync::bus.tx = {42, 77};
      ParameterSync::bus.pending = true;
      busy[5] = true;
      FlightTasks::links(peers);
      assert(ParameterSync::bus.pending);
      busy[5] = false;
      FlightTasks::links(peers);
      assert(!ParameterSync::bus.pending && outgoing[5].id == ParameterSync::canBase+here);
      assert(outgoing[5].length == 8 && !memcmp(outgoing[5].data, &ParameterSync::bus.tx, 8));
    }
#endif
  }
  assert(!criticalDepth);
  std::printf("OK CAN FD count=%d, snapshots, routing, backpressure, CAN sync TX/RX and clock wraps\n", aircraftCount());
  return 0;
}
