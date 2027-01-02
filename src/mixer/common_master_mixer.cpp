#include "mixer/common_master_mixer.h"
#include "mixer/equivalent_master_mixer.h"
#include "mixer/segmented_master_mixer.h"
#include "mixer/ibs_master_mixer.h"
#include "config/aircraft_config.h"
#include "flight_mode_manager/control_modes.h"
#include "control/control_output.h"
#include "mixer/mix_controls.h"
#include "mixer/command_generation.h"
#include "math/math_utils.h"
#include "parameters/control_parameters.h"

namespace {
MixerStrategy mixerStrategy() {
  if (mixerStrategyCommand > 0.2f) return MixerStrategy::One;
  if (mixerStrategyCommand < 0.2f && mixerStrategyCommand > -0.2f) return MixerStrategy::Two;
  return MixerStrategy::Three; // 沿用原边界，两端恰好等于 ±0.2 时也选策略 3。
}

// 各滚转模式共用俯仰、方向舵、基础油门和偏航差动。
void mixCommonChannels(bool manual, MixerStrategy strategy) {
  const float pitch = manual ? manual_input[1] :
      (activePitchController == PitchController::INDI ? pitchIndiControlOutput.indiOutput
                                                      : pitchPidControlOutput.pidOutput);
  const float yaw = manual ? manual_input[3] : yawRateControlOutput.pidOutput;
  const float throttle = manual ? manual_input[2] : throttleControlOutput.throttleCommand;
  commands.local.elevator = -pitch; // 抬头指令为正，舵面下偏为正。
  commands.local.rudder = -yaw;
  commands.local.throttle = throttle;
  for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
    slaveTargets[i] = {};
    if (i < static_cast<unsigned>(aircraftCount() - 1)) {
      slaveTargets[i].pitch = targets.pitch;
      commands.slaves[i].rudder = -yaw;
    }
  }

  auto &s = commands.slaves; // B、C、D、E、F、G
  switch (aircraftCount()) {
    case 3:
      if (strategy == MixerStrategy::One) {
        s[0].throttle = throttle + 0.8 * yaw;
        s[1].throttle = throttle - 0.8 * yaw;
      } else {
        s[0].throttle = throttle + keeppositive(1.2 * yaw);
        s[1].throttle = throttle + keeppositive(-1.2 * yaw);
        // 策略 3 的零前馈也保留 B 上偏、C 下偏的符号，兼容原命令帧。
        if (strategy == MixerStrategy::Three) {
          s[0].elevator = -0.0f;
          s[1].elevator = 0.0f;
        }
      }
      break;
    case 5:
      s[0].throttle = throttle + 0.8 * yaw;
      s[1].throttle = throttle - 0.8 * yaw;
      s[2].throttle = throttle + 1.0 * yaw;
      s[3].throttle = throttle - 1.0 * yaw;
      break;
    case 7:
      s[0].throttle = throttle + 0.8 * yaw;
      s[1].throttle = throttle - 0.8 * yaw;
      s[2].throttle = 0.92 * throttle + 1.0 * yaw;
      s[3].throttle = 0.92 * throttle - 1.0 * yaw;
      s[4].throttle = 0.85 * throttle + 1.5 * yaw;
      s[5].throttle = 0.85 * throttle - 1.5 * yaw;
      break;
  }
}

void mixCommonAilerons(const RollAllocation &roll) {
  for (int i = 0; i < aircraftCount(); ++i) {
    auto &target = i == 0 ? commands.local : commands.slaves[i - 1];
    target.aileron1 = roll.aircraft[i].left;
    target.aileron2 = roll.aircraft[i].right;
  }
  auto &local = commands.local;
  const float brake = brakeEnabled ? ControlParameters::brake_aileron_offset : 0.0f;
  local.aileron1 += brake;
  local.aileron2 += brake;
  const float compensation = ControlParameters::elevator_aileron_gain * local.elevator;
  local.aileron1 += compensation + rollDampingControlOutput.dampingCommand;
  local.aileron2 += compensation - rollDampingControlOutput.dampingCommand;
}
} // namespace

void mixMasterCommands() {
  const bool manual = currentFlightMode == MANUAL_MODE;
  const MixerStrategy strategy = mixerStrategy();
  mixCommonChannels(manual, strategy);

  RollAllocation roll{};
  if (rollIbsControlOutput.selected)
    roll = mixIbsRoll(rollIbsControlOutput);
  else if (segmentedRollControlOutput.selected)
    roll = mixSegmentedRoll(segmentedRollControlOutput);
  else
    roll = mixEquivalentRoll(manual, strategy);
  mixCommonAilerons(roll);
}
