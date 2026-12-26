#include "mixer/equivalent_master_mixer.h"
#include "flight_mode_manager/control_modes.h"
#include "control/control_output.h"
#include "mixer/mix_controls.h"
#include "math/math_utils.h"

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
  return result;
}
