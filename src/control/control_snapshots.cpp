#include "control/control_snapshots.h"
#include "hil/hil_clock.h"
#include "control/control_pipeline.h"
#include "control/control_output.h"
#include "mixer/command_generation.h"
#include "flight_mode_manager/control_modes.h"
#include "air_sensor/airspeed_filter.h"
#include "airspeed/throttle_controller.h"
#include "config/aircraft_config.h"
#include "links/interaircraft_comm.h"
#include "parameters/control_parameters.h"
#include "sensors/sensor_processing.h"
#include "tasks/shared_state.h"
#include <cstring>

namespace {
using ControlSnapshots::Inputs;
using ControlSnapshots::Outputs;

void captureImu(ImuFeedback &imu) {
#if COFLY_BUILD_HIL
  // 每个节点的 HIL_STATE 都含本机空速。直通油门时也由 Hil::Prepare 按采样周期更新。
  imu.localAirspeed = airspeed;
#else
  imu.localAirspeed = freshLocalAirspeed();
#endif
  std::memcpy(imu.quat, quat, sizeof(quat));
  std::memcpy(imu.acc, acc, sizeof(acc));
  std::memcpy(imu.att, att, sizeof(att));
  std::memcpy(imu.ang_vel, ang_vel, sizeof(ang_vel));
  std::memcpy(imu.ang_vel_filtered, ang_vel_filtered, sizeof(ang_vel_filtered));
  std::memcpy(imu.ang_acc, ang_acc, sizeof(ang_acc));
}

// Mixer 和会话初始化共用同一份发布字段列表，未启用的控制器由空白快照提供零输出。
void publishControllerOutputs(const Outputs &out) {
  pitchPidControlOutput = out.pitch.pid;
  pitchIndiControlOutput = out.pitch.indi;
  yawRateControlOutput = out.yaw;
  rollDampingControlOutput = out.damping;
  equivalentRollControlOutput = out.roll.equivalent.roll;
  segmentedRollControlOutput = out.roll.segmented;
  rollIbsControlOutput = out.roll.ibs;
  configurationControlOutput = out.roll.equivalent.configuration;
}

Inputs latest, pendingImu;
Outputs completed;
bool haveInput, haveRadio, haveResult;
uint32_t pendingWork;
AirspeedSample pendingAirspeed;
bool airspeedPending;
// AirspeedBasedControl 发布完整油门结果，Flight Mode Manager 在直通时跟随杆量。
ThrottleControlOutput throttleSnapshot;

bool automaticThrottleEnabled(const ControlIntent &intent) {
  return isStabilizedMode(intent.mode) && ControlParameters::airspeed_control_enabled;
}

// Caller holds the snapshot lock. Mode changes invalidate incompatible results
// even during a gap in IMU publications.
void setIntentLocked(const ControlIntent &intent, bool automatic) {
  auto &control = latest.sample;
  const bool modeChanged = intent.mode != control.intent.mode;
  if (modeChanged) ++control.modeEpoch;
  if (modeChanged || intent.pitch != control.intent.pitch) ++control.pitchEpoch;
  if (modeChanged || intent.roll != control.intent.roll) ++control.rollEpoch;
  const bool throttleChanged = modeChanged || automatic != control.automaticThrottle ||
      ThrottleController::idle(intent.targets.throttle) != ThrottleController::idle(control.intent.targets.throttle);
  if (throttleChanged) ++control.throttleEpoch;
  // 切换时立即作废旧闭环结果。直通、失效和近零杆不必等待下一次空速采样。
  if (aircraftId() == 1 && (throttleChanged || !throttleSnapshot.speedControlActive))
    throttleSnapshot = ThrottleController::direct(intent.targets.throttle, automatic,
                                                   throttleSnapshot.filteredAirspeed);
  control.automaticThrottle = automatic;
  control.intent = intent;
}
} // namespace

namespace ControlSnapshots {
bool Inputs::rollReady() const {
  // 多机主机只需左右各收到过一次有效状态，之后沿用两侧最新值。
  return aircraftId() == 1 && (aircraftIsSingle() || sides == LinkSide::Both);
}

void reset() {
  latest = {};
  pendingImu = {};
  completed = {};
  haveInput = haveRadio = haveResult = false;
  pendingWork = 0;
  pendingAirspeed = {};
  airspeedPending = false;
  throttleSnapshot = {};
  publishControllerOutputs(completed);
  throttleControlOutput = {};
}

// 读取时消费通知对应的快照。若期间切过模式，留给下一拍重新生成。
bool take(uint32_t mode, Inputs &input) {
  SharedStateGuard guard;
  if (!pendingWork || pendingWork != mode || pendingImu.sample.modeEpoch != latest.sample.modeEpoch) return false;
  input = pendingImu;
  pendingWork = 0;
  return true;
}

// 控制计算期间也可能切换模式，发布前再次核对。
bool publish(Outputs &out) {
  SharedStateGuard guard;
  if (out.sample.modeEpoch != latest.sample.modeEpoch) return false;
  out.sample.revision = completed.sample.revision + 1;
  completed = out;
  haveResult = true;
  return true;
}

// 只保留最新一份。通知与取数之间若再次发布，后续通知不能重复消费同一份样本。
void publishAirspeed(const AirspeedSample &sample) {
  SharedStateGuard guard;
  pendingAirspeed = sample;
  airspeedPending = true;
}

AirspeedSample latestAirspeed() {
  SharedStateGuard guard;
  return pendingAirspeed;
}

bool takeAirspeed(AirspeedSample &sample) {
  SharedStateGuard guard;
  if (!airspeedPending) return false;
  sample = pendingAirspeed;
  airspeedPending = false;
  return true;
}

ThrottleInput readThrottle() {
  SharedStateGuard guard;
  const auto &sample = latest.sample;
  return {sample.intent.targets.throttle, sample.automaticThrottle, sample.throttleEpoch};
}

bool publishThrottle(uint32_t epoch, const ThrottleControlOutput &result) {
  SharedStateGuard guard;
  if (epoch != latest.sample.throttleEpoch) return false;
  throttleSnapshot = result;
  return true;
}

bool readForMixer(ControlSample &input, const uint32_t *lastRevision) {
  SharedStateGuard guard;
  if (!haveResult || completed.sample.modeEpoch != latest.sample.modeEpoch) return false;
  if (lastRevision && completed.sample.revision == *lastRevision) return false;
  input = completed.sample;
  publishControllerOutputs(completed);
  throttleControlOutput = throttleSnapshot;
  return true;
}
} // namespace ControlSnapshots

void updateFlightModeManager(bool newValidFrame) {
  if (aircraftId() != 1) return;
  if (newValidFrame) haveRadio = true;
  const auto intent = readControlIntent({}, haveRadio);
  const bool automatic = automaticThrottleEnabled(intent);
  SharedStateGuard guard;
  setIntentLocked(intent, automatic);
}

uint32_t publishImuWork(uint32_t readCycles, uint32_t sampleUs) {
  ImuFeedback imu;
  captureImu(imu);
  const bool master = aircraftId() == 1;
  ControlIntent parent;
  if (!master) parent = readControlIntent(latestParentCommand());
  SharedStateGuard guard;
  if (!master) setIntentLocked(parent, automaticThrottleEnabled(parent));
  auto &sample = latest.sample;
  const uint32_t elapsed = sampleUs - sample.sampleUs;
  if (haveInput && elapsed) imu.dt = elapsed * 1.e-6f;
  sample.imu = imu;
  sample.readCycles = readCycles;
  sample.sampleUs = sampleUs;
  if (sample.intent.roll == RollController::Ibs) {
    sample.linkUs = interaircraftClockUs();
    sample.rollAirspeed = pendingAirspeed.valid && sample.linkUs - pendingAirspeed.timeUs <= AirspeedTimeoutUs
        ? pendingAirspeed.value : 0.0f;
  }
  ++sample.sequence;
  haveInput = true;
  pendingImu = latest;
  pendingWork = isStabilizedMode(sample.intent.mode) ? ControlWork::Stabilize : ControlWork::Manual;
  return pendingWork;
}

void publishPeerSamples(uint8_t sides, const AircraftPeerState &peers, uint8_t ready) {
  if (aircraftIsSingle() || !(sides & LinkSide::Both)) return;
  SharedStateGuard guard;
  for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
    const auto side = (i & 1u) ? LinkSide::Right : LinkSide::Left;
    if (!(sides & side)) continue;
    std::memcpy(latest.sample.peers.attitude[i], peers.attitude[i], sizeof(peers.attitude[i]));
    latest.sample.peers.rollRate[i] = peers.rollRate[i];
    latest.sample.peers.pitchRate[i] = peers.pitchRate[i];
    latest.sample.peers.yawRate[i] = peers.yawRate[i];
    if (aircraftCount() == 3 && i < 2) latest.sample.peers.dynamics[i] = peers.dynamics[i];
  }
  latest.sides |= sides & ready & LinkSide::Both;
}
