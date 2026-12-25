#include "control/control_pipeline.h"
#include "control/control_output.h"
#include "control/command_generation.h"
#include "control/master_controller.h"
#include "control/control_modes.h"
#include "control/controller_instances.h"
#include "allocation/command_fusion.h"
#include "allocation/common_master_mixer.h"
#include "allocation/slave_mixer.h"
#include "config/aircraft_config.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "parameters/control_parameters.h"
#include "sensors/sensor_processing.h"
#include "system/rtos_sync.h"
#include <cstring>

ControlCycleOutput commands{};

namespace {
void captureImu(ImuFeedback &imu) {
  std::memcpy(imu.quat, quat, sizeof(quat));
  std::memcpy(imu.acc, acc, sizeof(acc));
  std::memcpy(imu.att, att, sizeof(att));
  std::memcpy(imu.ang_vel, ang_vel, sizeof(ang_vel));
  std::memcpy(imu.ang_vel_filtered, ang_vel_filtered, sizeof(ang_vel_filtered));
  std::memcpy(imu.ang_acc, ang_acc, sizeof(ang_acc));
}

// Both stages use this same frozen set of inputs, including the remote wings.
struct Inputs {
  ControlSample sample;
  uint8_t sides = 0;
  bool rollReady() const {
    return aircraftId() == 1 && (aircraftIsSingle() || sides == LinkSide::Both);
  }
};
struct Outputs {
  ControlSample sample;
  PitchResult pitch;
  YawRateControlOutput yaw;
  RollDampingControlOutput damping;
  EquivalentRollResult roll;
};

// Mixer 和会话初始化共用同一份发布字段列表，未启用的控制器由空白快照提供零输出。
void publishControllerOutputs(const Outputs &out) {
  pitchPidControlOutput = out.pitch.pid;
  pitchIndiControlOutput = out.pitch.indi;
  yawRateControlOutput = out.yaw;
  rollDampingControlOutput = out.damping;
  equivalentRollControlOutput = out.roll.roll;
  segmentedRollControlOutput = out.roll.segmented;
  configurationControlOutput = out.roll.configuration;
}

Inputs latest, pendingImu;
Outputs completed;
bool haveInput, haveRadio, haveResult, manualPending, stabilizePending;
// Airspeed 发布完整油门结果，Flight Mode Manager 在直通时跟随杆量。
ThrottleControlOutput throttleSnapshot;

// Only Stabilize owns these fields and all angle/rate controller histories.
struct StabilizeState {
  uint32_t previousUs = 0, modeEpoch = 0, pitchEpoch = 0, rollEpoch = 0;
  bool started = false;
} state;

void runOuterLoops(const Inputs &in, Outputs &out) {
  const auto &input = in.sample;
  const auto &intent = input.intent;
  auto &controllers = controlControllers();
  const bool restartPitch = input.pitchEpoch != state.pitchEpoch;
  if (intent.pitch == PitchController::PID)
    controllers.pitchPid.updateAttitude(intent.targets.pitch, input.imu, restartPitch);
  else
    controllers.pitchIndi.updateAttitude(intent.targets.pitch, input.imu, restartPitch);
  if (in.rollReady())
    runRollAttitude(input, input.peers, input.rollEpoch != state.rollEpoch, out.roll);
}

void runRateLoops(const Inputs &in, bool modeChanged, Outputs &out) {
  const auto &input = in.sample;
  auto &controllers = controlControllers();
  if (input.intent.pitch == PitchController::PID)
    controllers.pitchPid.updateRate(input.imu, out.pitch.pid);
  else
    controllers.pitchIndi.updateRate(input.imu, input.sampleUs, out.pitch.indi);
  if (in.rollReady()) runRollRate(input.imu, modeChanged, out.roll);
  if (aircraftId() == 1) runYawController(input, modeChanged, out.yaw);
}

bool publishResult(const Inputs &in, Outputs &out) {
  out.sample = in.sample;
  // Local damping and joint measurements are also used in manual flight.
  controlControllers().rollDamping.update(in.sample.imu, out.damping);
  if (aircraftId() != 1 && in.sides)
    EquivalentRollController::measureConfiguration(in.sample.imu, in.sample.peers, out.roll.configuration);
  TaskCriticalSection guard;
  if (out.sample.modeEpoch != latest.sample.modeEpoch) return false;
  out.sample.revision = completed.sample.revision + 1;
  completed = out;
  haveResult = true;
  return true;
}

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
  if (modeChanged || intent.segmented != control.intent.segmented) ++control.rollEpoch;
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

void resetControlPipeline() {
  latest = {};
  pendingImu = {};
  completed = {};
  haveInput = haveRadio = haveResult = manualPending = stabilizePending = false;
  state = {};
  throttleSnapshot = {};

  controlControllers() = {};
  initializeInitialControlMode();
  publishControllerOutputs(completed);
  throttleControlOutput = {};
  commands = {};
  targets = {};
  for (auto &target : slaveTargets) target = {};
  for (auto &command : slaveCommands) command = {};
}

uint32_t updateFlightModeManager(bool newValidFrame) {
  if (aircraftId() != 1) return 0;
  // 主机由 Flight Mode Manager 发布。首帧后即使停帧，也沿用上一次有效的输入。
  if (newValidFrame) haveRadio = true;
  const auto intent = readControlIntent({}, haveRadio);
  const bool automatic = automaticThrottleEnabled(intent);
  TaskCriticalSection guard;
  const auto &old = latest.sample.intent;
  const bool changed = intent.mode != old.mode || intent.brake != old.brake ||
      intent.strategy != old.strategy ||
      std::memcmp(intent.manual, old.manual, sizeof(intent.manual)) != 0 ||
      std::memcmp(&intent.targets, &old.targets, sizeof(intent.targets)) != 0;
  setIntentLocked(intent, automatic);
  if (intent.mode != MANUAL_MODE) {
    manualPending = false;
    return 0;
  }
  stabilizePending = false;
  // An expiry wake with no new frame must not advance the manual path.
  if (newValidFrame || changed) manualPending = true;
  return manualPending ? ControlWork::Manual : 0u;
}

uint32_t publishImuWork(uint32_t readCycles, uint32_t sampleUs) {
  ImuFeedback imu;
  captureImu(imu);
  const bool master = aircraftId() == 1;
  ControlIntent parent;
  if (!master) parent = readControlIntent(latestParentCommand());
  TaskCriticalSection guard;
  if (!master) setIntentLocked(parent, automaticThrottleEnabled(parent));
  auto &sample = latest.sample;
  const uint32_t elapsed = sampleUs - sample.sampleUs;
  if (haveInput && elapsed) imu.dt = elapsed * 1.e-6f;
  sample.imu = imu;
  sample.readCycles = readCycles;
  sample.sampleUs = sampleUs;
  ++sample.sequence;
  haveInput = true;
  if (isStabilizedMode(sample.intent.mode)) {
    pendingImu = latest;
    stabilizePending = true;
    manualPending = false;
    return ControlWork::Stabilize;
  }
  stabilizePending = false;
  if (master) return 0;
  manualPending = true;
  return ControlWork::Manual;
}

void publishPeerSamples(uint8_t sides, const AircraftPeerState &peers) {
  if (aircraftIsSingle() || !(sides & LinkSide::Both)) return;
  TaskCriticalSection guard;
  for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
    const auto side = (i & 1u) ? LinkSide::Right : LinkSide::Left;
    if (!(sides & side)) continue;
    std::memcpy(latest.sample.peers.attitude[i], peers.attitude[i], sizeof(peers.attitude[i]));
    latest.sample.peers.rollRate[i] = peers.rollRate[i];
  }
  latest.sides |= sides & LinkSide::Both;
}

bool processStabilize(bool *rollUpdated) {
  Inputs in;
  {
    TaskCriticalSection guard;
    if (!stabilizePending || !isStabilizedMode(latest.sample.intent.mode)) return false;
    in = pendingImu;
    stabilizePending = false;
  }
  auto &input = in.sample;
  const bool modeChanged = !state.started || input.modeEpoch != state.modeEpoch;
  const uint32_t elapsed = input.sampleUs - state.previousUs;
  if (!modeChanged && elapsed) input.imu.dt = elapsed * 1.e-6f;
  Outputs out{};
  runOuterLoops(in, out);
  runRateLoops(in, modeChanged, out);
  state.previousUs = input.sampleUs;
  state.modeEpoch = input.modeEpoch;
  state.pitchEpoch = input.pitchEpoch;
  state.started = true;
  const bool ranRoll = in.rollReady();
  if (ranRoll) state.rollEpoch = input.rollEpoch;
  if (rollUpdated) *rollUpdated = ranRoll;
  return publishResult(in, out);
}

bool processManual() {
  Inputs in;
  {
    TaskCriticalSection guard;
    if (!manualPending || latest.sample.intent.mode != MANUAL_MODE) return false;
    in = latest;
    manualPending = false;
  }
  Outputs out{};
  if (in.rollReady()) {
    const auto feedback = readRollFeedback(in.sample.imu, in.sample.peers);
    EquivalentRollController::measureRoll(feedback, false, out.roll.roll);
    if (!aircraftIsSingle())
      EquivalentRollController::measureConfiguration(in.sample.imu, in.sample.peers, out.roll.configuration);
  }
  return publishResult(in, out);
}

bool processAirspeed(const AirspeedSample &sample) {
  float target;
  bool automatic;
  uint32_t epoch;
  {
    TaskCriticalSection guard;
    const auto &input = latest.sample;
    target = input.intent.targets.throttle;
    automatic = input.automaticThrottle;
    epoch = input.throttleEpoch;
  }
  const auto result = controlControllers().throttle.update(target, automatic, epoch, sample);
  TaskCriticalSection guard;
  if (epoch != latest.sample.throttleEpoch) return false;
  throttleSnapshot = result;
  return true;
}

bool mixLatestControls(ControlSample &input, const uint32_t *lastRevision) {
  {
    TaskCriticalSection guard;
    if (!haveResult || completed.sample.modeEpoch != latest.sample.modeEpoch) return false;
    if (lastRevision && completed.sample.revision == *lastRevision) return false;
    input = completed.sample;
    publishControllerOutputs(completed);
    throttleControlOutput = throttleSnapshot;
  }
  latchControlIntent(input);
  commands = {};
  if (aircraftId() == 1) {
    mixMasterCommands();
    generateSlaveCommand();
  } else {
    mixSlaveCommands();
    fuseSlaveCommands();
  }
  return true;
}
