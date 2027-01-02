#include "mixer/equivalent_master_mixer.h"
#include "flight_mode_manager/control_modes.h"
#include "control/control_output.h"
#include "mixer/mix_controls.h"
#include "mixer/command_generation.h"
#include "math/math_utils.h"
#include "math/units.h"

namespace {
// 构型角误差超过 20° 时，按误差与阈值的比例放大标称增益。
float configurationGain(unsigned joint, float nominal) {
  const float error = fabsf(configurationControlOutput.angleErrors[joint]);
  constexpr float limit = Units::toRadians(20.0f);
  if (!(error > limit)) return nominal;
  return nominal * error / limit;
}

void addEquivalentConfiguration(MixerStrategy strategy, RollAllocation &roll) {
  auto &a = roll.aircraft;
  const auto &pid = configurationControlOutput.pidOutputs;
  const float ab = pid[0], ac = pid[1], bd = pid[2], ce = pid[3], df = pid[4], eg = pid[5];
  switch (aircraftCount()) {
    case 3: {
      const float kab = configurationGain(0, 0.8f);
      const float kac = configurationGain(1, 0.8f);
      if (strategy == MixerStrategy::One) {
        a[0].left = a[0].left - kab * 1.186 * ab + kac * 0.71 * ac;
        a[0].right = a[0].right + kac * 1.186 * ac - kab * 0.71 * ab;
        a[1].left = a[1].left + kab * ab - kac * 0.68 * ac;
        a[1].right = a[1].right - kac * 0.12 * ac - kab * 0.34 * ab;
        a[2].left = a[2].left + kab * 0.12 * ab + kac * 0.34 * ac;
        a[2].right = a[2].right - kac * ac + kab * 0.68 * ab;
      } else {
        a[0].left = a[0].left - kab * 1.0 * ab + kac * 0.65 * ac;
        a[0].right = a[0].right - kab * 0.65 * ab + kac * 1.0 * ac;
        a[1].left = a[1].left + kab * 0.864 * ab - kac * 0.62 * ac;
        a[1].right = a[1].right - kab * 0.27 * ab - kac * 0.08 * ac;
        a[2].left = a[2].left + kab * 0.08 * ab + kac * 0.27 * ac;
        a[2].right = a[2].right + kab * 0.62 * ab - kac * 0.864 * ac;
      }
      break;
    }
    case 5: {
      const float kab = configurationGain(0, 1.0f);
      const float kac = configurationGain(1, 1.0f);
      const float kbd = configurationGain(2, 0.9f);
      const float kce = configurationGain(3, 0.9f);
      a[0].left = a[0].left - 0.88 * kab * ab + 0.66 * kac * ac - 0.42 * kbd * bd
          + 0.26 * kce * ce;
      a[0].right = a[0].right - 0.66 * kab * ab + 0.88 * kac * ac - 0.27 * kbd * bd
          + 0.38 * kce * ce;
      a[1].left = a[1].left - 0.36 * kab * ab + 0.05 * kac * ac - 0.7 * kbd * bd - 0.01 * kce * ce;
      a[1].right = a[1].right - 0.76 * kab * ab + 0.31 * kac * ac - 0.6 * kbd * bd + 0.08 * kce * ce;
      a[2].left = a[2].left - 0.31 * kab * ab + 0.76 * kac * ac - 0.08 * kbd * bd + 0.6 * kce * ce;
      a[2].right = a[2].right - 0.05 * kab * ab + 0.36 * kac * ac - 0.01 * kbd * bd + 0.7 * kce * ce;
      a[3].left = a[3].left + 1.0 * kab * ab - 0.72 * kac * ac + 1.0 * kbd * bd - 0.38 * kce * ce;
      a[3].right = a[3].right + 0.44 * kab * ab - 0.42 * kac * ac + 0.06 * kbd * bd - 0.23 * kce * ce;
      a[4].left = a[4].left + 0.42 * kab * ab - kac * 0.44 * ac + 0.23 * kbd * bd - 0.06 * kce * ce;
      a[4].right = a[4].right + 0.72 * kab * ab - 1.0 * kac * ac + 0.38 * kbd * bd - 1.0 * kce * ce;
      break;
    }
    case 7: {
      const float kab = configurationGain(0, 1.0f);
      const float kac = configurationGain(1, 1.0f);
      const float kbd = configurationGain(2, 0.9f);
      const float kce = configurationGain(3, 0.9f);
      const float kdf = configurationGain(4, 0.6f);
      const float keg = configurationGain(5, 0.6f);
      a[0].left = a[0].left - 0.89 * kab * ab + 0.70 * kac * ac - 0.46 * kbd * bd
          + 0.31 * kce * ce - 0.18 * kdf * df + 0.14 * keg * eg;
      a[0].right = a[0].right - 0.70 * kab * ab + 0.89 * kac * ac - 0.31 * kbd * bd
          + 0.46 * kce * ce - 0.14 * kdf * df + 0.18 * keg * eg;
      a[1].left = a[1].left - 0.50 * kab * ab + 0.2 * kac * ac - 0.65 * kbd * bd + 0.05 * kce * ce
          - 0.41 * kdf * df + 0.01 * keg * eg;
      a[1].right = a[1].right - 0.83 * kab * ab + 0.47 * kac * ac - 0.57 * kbd * bd + 0.17 * kce * ce
          - 0.27 * kdf * df + 0.08 * keg * eg;
      a[2].left = a[2].left - 0.47 * kab * ab + 0.83 * kac * ac - 0.17 * kbd * bd + 0.57 * kce * ce
          - 0.08 * kdf * df + 0.27 * keg * eg;
      a[2].right = a[2].right - 0.2 * kab * ab + 0.50 * kac * ac - 0.05 * kbd * bd + 0.65 * kce * ce
          - 0.01 * kdf * df + 0.41 * keg * eg;
      a[3].left = a[3].left + 0.31 * kab * ab - 0.32 * kac * ac + 0.06 * kbd * bd - 0.21 * kce * ce
          - 0.27 * kdf * df - 0.12 * keg * eg;
      a[3].right = a[3].right - 0.12 * kab * ab - 0.06 * kac * ac - 0.44 * kbd * bd - 0.07 * kce * ce
          - 0.41 * kdf * df - 0.05 * keg * eg;
      a[4].left = a[4].left + 0.06 * kab * ab + kac * 0.12 * ac + 0.07 * kbd * bd + 0.44 * kce * ce
          + 0.05 * kdf * df + 0.41 * keg * eg;
      a[4].right = a[4].right + 0.32 * kab * ab - 0.31 * kac * ac + 0.21 * kbd * bd - 0.06 * kce * ce
          + 0.12 * kdf * df + 0.27 * keg * eg;
      a[5].left = a[5].left + 1.0 * kab * ab - 0.77 * kac * ac + 1.0 * kbd * bd - 0.44 * kce * ce
          + 1.0 * kdf * df - 0.24 * keg * eg;
      a[5].right = a[5].right + 0.69 * kab * ab - 0.56 * kac * ac + 0.54 * kbd * bd - 0.33 * kce * ce
          + 0.19 * kdf * df - 0.18 * keg * eg;
      a[6].left = a[6].left + 0.56 * kab * ab - kac * 0.69 * ac + 0.33 * kbd * bd - 0.54 * kce * ce
          + 0.18 * kdf * df - 0.19 * keg * eg;
      a[6].right = a[6].right + 0.77 * kab * ab - 1.0 * kac * ac + 0.44 * kbd * bd - 1.0 * kce * ce
          + 0.24 * kdf * df - 1.0 * keg * eg;
      break;
    }
  }
}

// 仅三机等效增稳的策略 2、3 使用附加俯仰目标。
void addEquivalentPitchTargets(MixerStrategy strategy) {
  if (strategy == MixerStrategy::Two) {
    slaveTargets[0].pitch += Units::toRadians(10.0f) * equivalentRollControlOutput.filteredPidOutput;
    slaveTargets[1].pitch += -Units::toRadians(10.0f) * equivalentRollControlOutput.filteredPidOutput;
  } else {
    const float rollCommand = equivalentRollControlOutput.pidOutput;
    const float coeab = fabsf(configurationControlOutput.angleErrors[0]) > Units::toRadians(20.0f)
        ? fabsf(configurationControlOutput.angleErrors[0]) / Units::toRadians(20.0f) : 0.8f;
    const float coeac = 1.0f;
    const float coeroll = 0.2f;
    const float ab = configurationControlOutput.pidOutputs[0], ac = configurationControlOutput.pidOutputs[1];
    // 与原 mixer 的两路原始副翼公式一致，不从缩放/刹车后的输出反推。
    const float b1 = 1.016 * coeroll * rollCommand + coeab * 0.864 * ab - coeac * 0.62 * ac;
    const float b2 = 0.593 * coeroll * rollCommand - coeab * 0.27 * ab - coeac * 0.08 * ac;
    const float c1 = -0.593 * coeroll * rollCommand + coeab * 0.08 * ab + coeac * 0.27 * ac;
    const float c2 = -1.016 * coeroll * rollCommand + coeab * 0.62 * ab - coeac * 0.864 * ac;
    slaveTargets[0].pitch += Units::toRadians(15.0f) * equivalentRollControlOutput.filteredPidOutput + Units::toRadians(3.0f) * (b1 + b2);
    slaveTargets[1].pitch += -Units::toRadians(15.0f) * equivalentRollControlOutput.filteredPidOutput + Units::toRadians(3.0f) * (c1 + c2);
  }
}
} // namespace

RollAllocation mixEquivalentRoll(bool manual, MixerStrategy strategy) {
  const float u = manual ? manual_input[0] : equivalentRollControlOutput.pidOutput;
  // 保留原增稳差动油门尺度，手动使用完整杆量。
  const float differential = manual ? u : 0.5f * u;
  auto &s = commands.slaves;
  RollAllocation result{};
  auto &a = result.aircraft; // 机身顺序 A、B、C、D、E、F、G
  switch (aircraftCount()) {
    case 1:
      a[0] = {u, -u};
      break;
    case 3: {
      const float scale = strategy == MixerStrategy::One ? 1.0f : 0.2f;
      a[0] = {0.1 * u, -0.1 * u};
      a[1] = {1.016 * scale * u, 0.593 * scale * u};
      a[2] = {-0.593 * scale * u, -1.016 * scale * u};
      if (strategy != MixerStrategy::One) {
        s[0].throttle += keeppositive(0.4 * differential);
        s[1].throttle += keeppositive(-0.4 * differential);
      }
      if (strategy == MixerStrategy::Three) {
        // B 上偏、C 下偏。手动模式也沿用原滤波量。
        const float filtered = equivalentRollControlOutput.filteredPidOutput;
        const float derivative = equivalentRollControlOutput.filteredPidOutputDerivative;
        const float divisor = activePitchController == PitchController::PID ? 200.0f : 1000.0f;
        s[0].elevator = (-100.0f * filtered - 5.0f * derivative) / divisor;
        s[1].elevator = (100.0f * filtered + 5.0f * derivative) / divisor;
      }
      break;
    }
    case 5: {
      const float scale = 1.2f;
      a[0] = {0.15 * scale * u, -0.15 * scale * u};
      a[1] = {0.417 * scale * u, 0.33 * scale * u};
      a[2] = {-0.33 * scale * u, -0.417 * scale * u};
      a[3] = {1.0 * scale * u, 0.75 * scale * u};
      a[4] = {-0.75 * scale * u, -1.0 * scale * u};
      break;
    }
    case 7: {
      const float scale = 1.8f;
      a[0] = {0.1 * scale * u, -0.1 * scale * u};
      a[1] = {0.4 * scale * u, 0.23 * scale * u};
      a[2] = {-0.23 * scale * u, -0.4 * scale * u};
      a[3] = {0.72 * scale * u, 0.55 * scale * u};
      a[4] = {-0.55 * scale * u, -0.72 * scale * u};
      a[5] = {1.0 * scale * u, 0.87 * scale * u};
      a[6] = {-0.87 * scale * u, -1.0 * scale * u};
      break;
    }
  }
  if (!manual && !aircraftIsSingle()) {
    addEquivalentConfiguration(strategy, result);
    if (aircraftCount() == 3 && strategy != MixerStrategy::One) addEquivalentPitchTargets(strategy);
  }
  return result;
}
