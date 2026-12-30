#include "mixer/common_master_mixer.h"
#include "mixer/equivalent_master_mixer.h"
#include "mixer/segmented_master_mixer.h"
#include "mixer/ibs_master_mixer.h"
#include "config/aircraft_config.h"
#include "flight_mode_manager/control_modes.h"
#include "control/control_output.h"
#include "mixer/mix_controls.h"
#include "math/math_utils.h"
#include "math/units.h"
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
  for (int i = 0; i < aircraftCount() - 1; ++i) commands.slaves[i].rudder = -yaw;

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

// 构型角误差超过 20° 时，按误差与阈值的比例放大标称增益。
float configurationGain(unsigned joint, float nominal) {
  const float error = fabsf(configurationControlOutput.angleErrors[joint]);
  constexpr float limit = Units::toRadians(20.0f);
  if (!(error > limit)) return nominal;
  return nominal*error / limit;
}

void mixConfiguration(MixerStrategy strategy, const RollAllocation &roll) {
  const auto &a = roll.aircraft;
  const auto &pid = configurationControlOutput.pidOutputs;
  const float ab = pid[0], ac = pid[1], bd = pid[2], ce = pid[3], df = pid[4], eg = pid[5];
  auto &s = commands.slaves; // B、C、D、E、F、G
  switch (aircraftCount()) {
    case 1:
      commands.local.aileron1 = a[0].left;
      commands.local.aileron2 = a[0].right;
      break;
    case 3: {
      const float kab = configurationGain(0, 0.8f);
      const float kac = configurationGain(1, 0.8f);
      if (strategy == MixerStrategy::One) {
        commands.local.aileron1 = a[0].left - kab * 1.186 * ab + kac * 0.71 * ac;
        commands.local.aileron2 = a[0].right + kac * 1.186 * ac - kab * 0.71 * ab;
        s[0].aileron1 = a[1].left + kab * ab - kac * 0.68 * ac;
        s[0].aileron2 = a[1].right - kac * 0.12 * ac - kab * 0.34 * ab;
        s[1].aileron1 = a[2].left + kab * 0.12 * ab + kac * 0.34 * ac;
        s[1].aileron2 = a[2].right - kac * ac + kab * 0.68 * ab;
      } else {
        commands.local.aileron1 = a[0].left - kab * 1.0 * ab + kac * 0.65 * ac;
        commands.local.aileron2 = a[0].right - kab * 0.65 * ab + kac * 1.0 * ac;
        s[0].aileron1 = a[1].left + kab * 0.864 * ab - kac * 0.62 * ac;
        s[0].aileron2 = a[1].right - kab * 0.27 * ab - kac * 0.08 * ac;
        s[1].aileron1 = a[2].left + kab * 0.08 * ab + kac * 0.27 * ac;
        s[1].aileron2 = a[2].right + kab * 0.62 * ab - kac * 0.864 * ac;
      }
      break;
    }
    case 5: {
      const float kab = configurationGain(0, 1.0f);
      const float kac = configurationGain(1, 1.0f);
      const float kbd = configurationGain(2, 0.9f);
      const float kce = configurationGain(3, 0.9f);
      commands.local.aileron1 = a[0].left - 0.88 * kab * ab + 0.66 * kac * ac - 0.42 * kbd * bd
          + 0.26 * kce * ce;
      commands.local.aileron2 = a[0].right - 0.66 * kab * ab + 0.88 * kac * ac - 0.27 * kbd * bd
          + 0.38 * kce * ce;
      s[0].aileron1 = a[1].left - 0.36 * kab * ab + 0.05 * kac * ac - 0.7 * kbd * bd - 0.01 * kce * ce;
      s[0].aileron2 = a[1].right - 0.76 * kab * ab + 0.31 * kac * ac - 0.6 * kbd * bd + 0.08 * kce * ce;
      s[1].aileron1 = a[2].left - 0.31 * kab * ab + 0.76 * kac * ac - 0.08 * kbd * bd + 0.6 * kce * ce;
      s[1].aileron2 = a[2].right - 0.05 * kab * ab + 0.36 * kac * ac - 0.01 * kbd * bd + 0.7 * kce * ce;
      s[2].aileron1 = a[3].left + 1.0 * kab * ab - 0.72 * kac * ac + 1.0 * kbd * bd - 0.38 * kce * ce;
      s[2].aileron2 = a[3].right + 0.44 * kab * ab - 0.42 * kac * ac + 0.06 * kbd * bd - 0.23 * kce * ce;
      s[3].aileron1 = a[4].left + 0.42 * kab * ab - kac * 0.44 * ac + 0.23 * kbd * bd - 0.06 * kce * ce;
      s[3].aileron2 = a[4].right + 0.72 * kab * ab - 1.0 * kac * ac + 0.38 * kbd * bd - 1.0 * kce * ce;
      break;
    }
    case 7: {
      const float kab = configurationGain(0, 1.0f);
      const float kac = configurationGain(1, 1.0f);
      const float kbd = configurationGain(2, 0.9f);
      const float kce = configurationGain(3, 0.9f);
      const float kdf = configurationGain(4, 0.6f);
      const float keg = configurationGain(5, 0.6f);
      commands.local.aileron1 = a[0].left - 0.89 * kab * ab + 0.70 * kac * ac - 0.46 * kbd * bd
          + 0.31 * kce * ce - 0.18 * kdf * df + 0.14 * keg * eg;
      commands.local.aileron2 = a[0].right - 0.70 * kab * ab + 0.89 * kac * ac - 0.31 * kbd * bd
          + 0.46 * kce * ce - 0.14 * kdf * df + 0.18 * keg * eg;
      s[0].aileron1 = a[1].left - 0.50 * kab * ab + 0.2 * kac * ac - 0.65 * kbd * bd + 0.05 * kce * ce
          - 0.41 * kdf * df + 0.01 * keg * eg;
      s[0].aileron2 = a[1].right - 0.83 * kab * ab + 0.47 * kac * ac - 0.57 * kbd * bd + 0.17 * kce * ce
          - 0.27 * kdf * df + 0.08 * keg * eg;
      s[1].aileron1 = a[2].left - 0.47 * kab * ab + 0.83 * kac * ac - 0.17 * kbd * bd + 0.57 * kce * ce
          - 0.08 * kdf * df + 0.27 * keg * eg;
      s[1].aileron2 = a[2].right - 0.2 * kab * ab + 0.50 * kac * ac - 0.05 * kbd * bd + 0.65 * kce * ce
          - 0.01 * kdf * df + 0.41 * keg * eg;
      s[2].aileron1 = a[3].left + 0.31 * kab * ab - 0.32 * kac * ac + 0.06 * kbd * bd - 0.21 * kce * ce
          - 0.27 * kdf * df - 0.12 * keg * eg;
      s[2].aileron2 = a[3].right - 0.12 * kab * ab - 0.06 * kac * ac - 0.44 * kbd * bd - 0.07 * kce * ce
          - 0.41 * kdf * df - 0.05 * keg * eg;
      s[3].aileron1 = a[4].left + 0.06 * kab * ab + kac * 0.12 * ac + 0.07 * kbd * bd + 0.44 * kce * ce
          + 0.05 * kdf * df + 0.41 * keg * eg;
      s[3].aileron2 = a[4].right + 0.32 * kab * ab - 0.31 * kac * ac + 0.21 * kbd * bd - 0.06 * kce * ce
          + 0.12 * kdf * df + 0.27 * keg * eg;
      s[4].aileron1 = a[5].left + 1.0 * kab * ab - 0.77 * kac * ac + 1.0 * kbd * bd - 0.44 * kce * ce
          + 1.0 * kdf * df - 0.24 * keg * eg;
      s[4].aileron2 = a[5].right + 0.69 * kab * ab - 0.56 * kac * ac + 0.54 * kbd * bd - 0.33 * kce * ce
          + 0.19 * kdf * df - 0.18 * keg * eg;
      s[5].aileron1 = a[6].left + 0.56 * kab * ab - kac * 0.69 * ac + 0.33 * kbd * bd - 0.54 * kce * ce
          + 0.18 * kdf * df - 0.19 * keg * eg;
      s[5].aileron2 = a[6].right + 0.77 * kab * ab - 1.0 * kac * ac + 0.44 * kbd * bd - 1.0 * kce * ce
          + 0.24 * kdf * df - 1.0 * keg * eg;
      break;
    }
  }
}

void mixCommonAilerons(MixerStrategy strategy, const RollAllocation &roll) {
  mixConfiguration(strategy, roll);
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
  mixCommonAilerons(strategy, roll);
}
