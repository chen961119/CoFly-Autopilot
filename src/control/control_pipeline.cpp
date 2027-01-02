#include "control/control_pipeline.h"
#include "control/control_snapshots.h"
#include "control/control_output.h"
#include "mixer/command_generation.h"
#include "mixer/mix_controls.h"
#include "mixer/ibs_master_mixer.h"
#include "control/master_controller.h"
#include "flight_mode_manager/control_modes.h"
#include "control/controller_instances.h"
#include "config/aircraft_config.h"

namespace {
using ControlSnapshots::Inputs;
using ControlSnapshots::Outputs;

// 历史量仅由增稳控制更新。切回增稳时用模式版本识别初次执行。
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
  if (in.rollReady()) runRollRate(input, out.roll);
  if (aircraftId() == 1) runYawController(input, modeChanged, out.yaw);
}

// 只抑制三机 IBS 的本机差动项。B/C 依据本拍锁存的上级命令，保留本机俯仰交联。
void updateLocalFeedback(const Inputs &in, Outputs &out) {
  const auto &intent = in.sample.intent;
  const bool suppress = aircraftCount() == 3 && intent.mode == STABILIZE_MODE &&
      (aircraftId() == 1 ? out.roll.ibs.selected && ibsAllocationSettings.suppressLocalDamping
                         : intent.parent.suppressRollDamping);
  if (suppress)
    out.damping = {};
  else
    controlControllers().rollDamping.update(in.sample.imu, out.damping);
  if (aircraftId() != 1 && in.sides)
    EquivalentRollController::measureConfiguration(in.sample.imu, in.sample.peers, out.roll.equivalent.configuration);
}

void stabilize(Inputs &in, Outputs &out) {
  auto &input = in.sample;
  const bool modeChanged = !state.started || input.modeEpoch != state.modeEpoch;
  const uint32_t elapsed = input.sampleUs - state.previousUs;
  if (!modeChanged && elapsed) input.imu.dt = elapsed * 1.e-6f;

  runOuterLoops(in, out);
  runRateLoops(in, modeChanged, out);

  state.previousUs = input.sampleUs;
  state.modeEpoch = input.modeEpoch;
  state.pitchEpoch = input.pitchEpoch;
  state.started = true;
  if (in.rollReady()) state.rollEpoch = input.rollEpoch;
}

void measureManualRoll(const Inputs &in, Outputs &out) {
  if (!in.rollReady()) return;
  const auto feedback = readRollFeedback(in.sample.imu, in.sample.peers);
  EquivalentRollController::measureRoll(feedback, false, out.roll.equivalent.roll);
  if (!aircraftIsSingle())
    EquivalentRollController::measureConfiguration(in.sample.imu, in.sample.peers, out.roll.equivalent.configuration);
}
} // namespace

// 使用同一份锁存输入计算手动或增稳结果。只有增稳分支更新控制器历史。
void computeControl(uint32_t work, ControlSnapshots::Inputs &in, ControlSnapshots::Outputs &out) {
  if (work == ControlWork::Manual)
    measureManualRoll(in, out);
  else
    stabilize(in, out);

  out.sample = in.sample;
  updateLocalFeedback(in, out);
}

void resetControlPipeline() {
  ControlSnapshots::reset();
  state = {};
  controlControllers() = {};
  initializeInitialControlMode();
  commands = {};
  targets = {};
  for (auto &target : slaveTargets) target = {};
  for (auto &command : slaveCommands) command = {};
}
