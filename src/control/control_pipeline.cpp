#include "control/control_pipeline.h"
#include "control/control_output.h"
#include "control/command_generation.h"
#include "control/master_controller.h"
#include "control/slave_controller.h"
#include "control/control_modes.h"
#include "control/controller_instances.h"
#include "allocation/common_master_mixer.h"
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

PitchResult runPitch(const ControlSample &input, bool changed) {
  const auto &intent = input.intent;
  auto &controllers = controlControllers();
  controllers.pitchPid.prepare(changed);
  controllers.pitchIndi.prepare(intent.targets.pitch, changed);
  const bool enabled = isStabilizedMode(intent.mode);
  const bool pid = enabled && intent.pitch == PitchController::PID;
  PitchResult out{};
  controllers.pitchPid.updateAttitude(intent.targets.pitch, pid, input.imu, out.pid);
  controllers.pitchPid.updateRate(pid, input.imu, out.pid);
  controllers.pitchIndi.update(intent.targets.pitch, enabled && !pid, input.imu, out.indi);
  return out;
}

// Writers calculate on their own stacks. Only bounded copies and event
// bookkeeping take place under a critical section, never the control laws.
ControlSample latest;
bool haveInput = false;
AircraftPeerState latestPeers;
EquivalentRollGate gate;

constexpr uint32_t localWork = ControlWork::Pitch | ControlWork::LocalRoll;
uint32_t localControllerWork() {
  return localWork | (aircraftId() == 1 ? ControlWork::Yaw : 0u);
}

template<typename T> struct Result {
  T value{};
  uint32_t epoch = 0;
  void publish(const T &next, uint32_t version) {
    TaskCriticalSection guard;
    value = next;
    epoch = version;
    ++latest.revision;
  }
  T forEpoch(uint32_t version) const { return version == epoch ? value : T{}; }
};
Result<PitchResult> pitch;
Result<YawRateControlOutput> yaw;
Result<RollDampingControlOutput> damping;
Result<EquivalentRollResult> equivalentRoll;
Result<ThrottleControlOutput> speed;

struct Subscriber {
  uint32_t sequence = 0, epoch = 0, previousUs = 0;
  bool started = false, changed = false;
  bool take(ControlSample &input, AircraftPeerState *peers = nullptr) {
    {
      TaskCriticalSection guard;
      if (!haveInput || (started && sequence == latest.sequence)) return false;
      if (peers) {
        if (!gate.take()) return false;
        *peers = latestPeers;
      }
      input = latest;
    }
    changed = input.modeEpoch != epoch;
    // Each controller advances once per consumed publication. Duplicate
    // notifications and coalesced updates cannot run a PID twice on one IMU.
    const uint32_t elapsed = input.sampleUs - previousUs;
    const float sampleDt = input.imu.dt;
    if (started && elapsed && !changed) input.imu.dt = elapsed * 1.e-6f;
    // A missing wing freezes the integrators. On resumption use just the
    // observed local step for I, retaining the true elapsed time for D/LPF.
    input.imu.rollIntegralDt = peers ? sampleDt : input.imu.dt;
    previousUs = input.sampleUs;
    started = true;
    sequence = input.sequence;
    epoch = input.modeEpoch;
    return true;
  }
};
Subscriber pitchSub, yawSub, rollSub, equivalentRollSub;
EquivalentRollResult lastEquivalentRoll;
uint32_t previousAirUs, airEpoch;
bool haveAir;
} // namespace

void resetControlPipeline() {
  latest = {};
  haveInput = false;
  latestPeers = {};
  gate = {};
  pitch = {};
  yaw = {};
  damping = {};
  equivalentRoll = {};
  speed = {};
  pitchSub = yawSub = rollSub = equivalentRollSub = {};
  lastEquivalentRoll = {};
  previousAirUs = airEpoch = 0;
  haveAir = false;
}

uint32_t publishImuWork(uint32_t readCycles, uint32_t sampleUs) {
  const bool equivalentRollReady = publishControlSample(readCycles, sampleUs);
  uint32_t work = localControllerWork();
  if (equivalentRollReady) work |= ControlWork::EquivalentRoll;
  return work;
}

bool publishControlSample(uint32_t readCycles, uint32_t sampleUs) {
  ControlSample next;
  next.intent = readControlIntent(latestParentCommand());
  next.readCycles = readCycles;
  next.sampleUs = sampleUs;
  captureImu(next.imu);
  next.automaticThrottle = isStabilizedMode(next.intent.mode) && ControlParameters::airspeed_control_enabled;
  TaskCriticalSection guard;
  const bool changed = next.intent.mode != latest.intent.mode || next.intent.pitch != latest.intent.pitch;
  next.modeEpoch = latest.modeEpoch + changed;
  const bool resetSpeed = next.automaticThrottle != latest.automaticThrottle ||
      (next.intent.targets.throttle <= 0.02f) != (latest.intent.targets.throttle <= 0.02f);
  next.throttleEpoch = latest.throttleEpoch + resetSpeed;
  next.sequence = latest.sequence + 1;
  next.revision = latest.revision + 1;
  const uint32_t elapsed = sampleUs - latest.sampleUs;
  if (haveInput && elapsed) next.imu.dt = elapsed * 1.e-6f;
  latest = next;
  haveInput = true;
  return !aircraftIsSingle() && aircraftId() == 1 && gate.publish(EquivalentRollGate::Local);
}

bool publishPeerSamples(uint8_t sides, const AircraftPeerState &peers) {
  TaskCriticalSection guard;
  latestPeers = peers;
  return aircraftId() == 1 && gate.publish(sides);
}

bool processPitch() {
  auto &subscriber = pitchSub;
  ControlSample input;
  if (!subscriber.take(input)) return false;
  const auto out = runPitch(input, subscriber.changed);
  pitch.publish(out, input.modeEpoch);
  return true;
}

bool processYaw() {
  auto &subscriber = yawSub;
  ControlSample input;
  if (!subscriber.take(input)) return false;
  YawRateControlOutput out{};
  runYawController(input, subscriber.changed, out);
  yaw.publish(out, input.modeEpoch);
  return true;
}

bool processLocalRoll() {
  auto &subscriber = rollSub;
  ControlSample input;
  if (!subscriber.take(input)) return false;
  RollDampingControlOutput out{};
  controlControllers().rollDamping.update(input.imu, out);
  if (aircraftIsSingle()) {
    runEquivalentRollController(input, AircraftPeerState{}, subscriber.changed, lastEquivalentRoll);
    equivalentRoll.publish(lastEquivalentRoll, input.modeEpoch);
  }
  damping.publish(out, input.modeEpoch);
  return true;
}

bool processEquivalentRoll() {
  auto &subscriber = equivalentRollSub;
  auto &out = lastEquivalentRoll;
  ControlSample input;
  AircraftPeerState peers;
  if (!subscriber.take(input, &peers)) return false;
  runEquivalentRollController(input, peers, subscriber.changed, out);
  equivalentRoll.publish(out, input.modeEpoch);
  return true;
}

bool processAirspeed(const AirspeedSample &sample) {
  ControlSample input;
  {
    TaskCriticalSection guard;
    if (!haveInput) return false;
    input = latest;
  }
  const uint32_t period = haveAir ? sample.timeUs - previousAirUs : AirspeedPeriodUs;
  previousAirUs = sample.timeUs;
  haveAir = true;
  if (airEpoch != input.throttleEpoch) controlControllers().throttle.resetIntegral();
  airEpoch = input.throttleEpoch;
  speed.publish(runAirspeedController(input, sample, period * 1.e-6f), input.throttleEpoch);
  return true;
}

bool mixLatestControls(ControlSample &input) {
  AircraftPeerState peers;
  {
    TaskCriticalSection guard;
    // A mixer tick samples completed outputs, even between two IMU updates.
    // Epochs reject incompatible modes, never a different IMU sequence.
    if (!haveInput) return false;
    input = latest;
    const auto p = pitch.forEpoch(input.modeEpoch);
    pitchPidControlOutput = p.pid;
    pitchIndiControlOutput = p.indi;
    yawRateControlOutput = yaw.forEpoch(input.modeEpoch);
    rollDampingControlOutput = damping.forEpoch(input.modeEpoch);
    const auto f = equivalentRoll.forEpoch(input.modeEpoch);
    equivalentRollControlOutput = f.roll;
    segmentedRollControlOutput = f.segmented;
    configurationControlOutput = f.configuration;
    throttleControlOutput = speed.forEpoch(input.throttleEpoch);
    if (aircraftId() != 1 || aircraftIsSingle()) peers = latestPeers;
  }
  if (aircraftId() != 1) {
    // Apply a newer upstream allocation between IMU publications. Mode changes
    // still enter through the IMU snapshot so a previous PID cannot leak in.
    const auto parent = latestParentCommand();
    if (parent.mode == input.intent.mode) {
      input.intent.parent = parent;
      input.intent.targets.pitch = parent.target.pitch;
    }
  }
  latchControlIntent(input.intent);
  commands = {};
  if (aircraftId() != 1 || aircraftIsSingle())
    EquivalentRollController::measureConfiguration(input.imu, peers, configurationControlOutput);
  if (aircraftId() == 1) {
    if (!airspeedValid()) throttleControlOutput = {};
    if (!throttleControlOutput.speedControlActive) {
      const float stick = input.intent.targets.throttle;
      throttleControlOutput.throttleCommand = input.automaticThrottle && stick <= 0.02f ? 0 : stick;
    }
    mixMasterCommands();
    generateSlaveCommand();
  } else {
    mixSlaveControl();
  }
  return true;
}
