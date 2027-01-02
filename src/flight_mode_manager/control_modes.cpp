#include "math/units.h"
#include "radio/radio_comm.h"
#include "mixer/command_generation.h"
#include "config/aircraft_config.h"
#include "flight_mode_manager/control_modes.h"
#include "parameters/control_parameters.h"

FlightMode currentFlightMode = MANUAL_MODE;
FlightMode previousFlightMode = MANUAL_MODE;
PitchController activePitchController = PitchController::PID;
PitchController previousPitchController = PitchController::PID;
SlaveCommand slaveCommand{};

float mixerStrategyCommand = 1.0f;
bool brakeEnabled = false;
bool controlModeChanged = false;
float manual_input[4]{};

namespace {
uint32_t lastPitchEpoch = 0, lastRollEpoch = 0;
}

bool isStabilizedMode(FlightMode mode) {
  return mode == STABILIZE_MODE;
}


void initializeInitialControlMode() {
  currentFlightMode = previousFlightMode = MANUAL_MODE;
  activePitchController = previousPitchController = PitchController::PID;
  slaveCommand = {};
  mixerStrategyCommand = 1.0f;
  brakeEnabled = false;
  controlModeChanged = false;
  lastPitchEpoch = lastRollEpoch = 0;
  for (float &input : manual_input) input = 0.0f;
}

ControlIntent readControlIntent(const SlaveCommand &parent, bool haveRadio) {
  ControlIntent intent;
  intent.parent = parent;
  intent.pitch = ControlParameters::pitch_controller == 1 ? PitchController::INDI : PitchController::PID;
  if (aircraftId() == 1) {
    // 主机：由本机遥控输入准备模式及混控配置。
    intent.mode = ControlParameters::flight_mode == 1 ? STABILIZE_MODE : MANUAL_MODE;
    intent.brake = ControlParameters::brake_enabled != 0;
    if (!aircraftIsSingle() && ControlParameters::roll_controller == 1)
      intent.roll = RollController::SegmentedPid;
    if (aircraftCount() == 3 && ControlParameters::roll_controller == 2)
      intent.roll = RollController::Ibs;

    // 首个有效输入之前保留手动杆量和目标的初值，避免把归一化零映射为半油门。
    if (!haveRadio) return intent;

    // 遥控直通量与物理目标分开保存，切换模式不改变各字段的尺度。
    intent.manual[0] = constrain(radio_channel1_normalized, -1.0f, 1.0f);
    intent.manual[1] = constrain(radio_channel2_normalized, -1.0f, 1.0f);
    intent.manual[2] = 0.5f * (constrain(radio_channel3_normalized, -1.0f, 1.0f) + 1.0f);
    intent.manual[3] = constrain(radio_channel4_normalized, -1.0f, 1.0f);

    // 主机每周期生成同一尺度的目标；手动混控只读取 intent.manual。
    intent.targets.roll = intent.manual[0] * Units::toRadians(ControlParameters::maxRoll);
    intent.targets.pitch = Units::toRadians(intent.manual[1] * ControlParameters::maxPitch + ControlParameters::Trim_pitch_angle);
    intent.targets.yawRate = intent.manual[3] * Units::toRadians(ControlParameters::maxYawRate);
    intent.targets.throttle = intent.manual[2];

    // 正值上反，左段加、右段减。各段相对整机指令偏转同一幅度，不逐段累加。
    const float angle = Units::toRadians(ControlParameters::configurationAngle);
    for (int s = 0; s < aircraftCount() - 1; ++s) {
      const float offset = s % 2 == 0 ? angle : -angle;
      intent.targets.segmentedRoll[s] = intent.targets.roll + offset;
      if (intent.roll == RollController::EquivalentPid)
        intent.targets.configuration[s] = offset; // 仅等效滚转控制子机减父机的相对角。
    }
  } else {
    // 与模式和目标同拍锁存，实飞参数任务在后台保存选择。
    intent.mode = intent.parent.mode;
    if (parent.pitchController) intent.pitch = *parent.pitchController;
    intent.targets.pitch = intent.parent.target.pitch;
  }
  return intent;
}

// Mixer is the only writer of the mode, target and manual-input globals.
void latchControlIntent(const ControlSample &sample) {
  const auto &intent = sample.intent;
  previousFlightMode = currentFlightMode;
  previousPitchController = activePitchController;
  currentFlightMode = intent.mode;
  activePitchController = intent.pitch;
  // 模式切换会同时递增两个版本。日志与控制器使用同一切换记录。
  controlModeChanged = sample.pitchEpoch != lastPitchEpoch || sample.rollEpoch != lastRollEpoch;
  lastPitchEpoch = sample.pitchEpoch;
  lastRollEpoch = sample.rollEpoch;
  mixerStrategyCommand = intent.strategy;
  brakeEnabled = intent.brake;
  for (unsigned i = 0; i < 4; ++i) manual_input[i] = intent.manual[i];
  targets = intent.targets;
  slaveCommand = intent.parent;
  if (aircraftId() >= 2 && aircraftId() <= 7)
    slaveTargets[aircraftId() - 2] = slaveCommand.target;
}
