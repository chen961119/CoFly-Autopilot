#include "airspeed/throttle_controller.h"
#include "air_sensor/airspeed_filter.h"
#include "parameters/control_parameters.h"
#include <stdint.h>
#include <string.h>

namespace {
// 发布版本启用 -ffast-math，使用位检查避免 isfinite 被优化为恒真。
bool finiteFloat(float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7f800000u) != 0x7f800000u;
}
float clamp(float value, float minimum, float maximum) {
  return value < minimum ? minimum : (value > maximum ? maximum : value);
}
bool validParameters() {
  using namespace ControlParameters;
  return finiteFloat(airspeed_min) && finiteFloat(airspeed_max) &&
      airspeed_min > 0 && airspeed_max > airspeed_min && airspeed_max <= 100 &&
      finiteFloat(Kp_airspeed) && Kp_airspeed >= 0 && Kp_airspeed <= 1 &&
      finiteFloat(Ki_airspeed) && Ki_airspeed >= 0 && Ki_airspeed <= 1 &&
      finiteFloat(throttle_cruise) && throttle_cruise >= 0 && throttle_cruise <= 1;
}

float targetSpeed(float stick) {
  using namespace ControlParameters;
  return airspeed_min + stick * (airspeed_max - airspeed_min);
}

float stickValue(float target) {
  return finiteFloat(target) ? clamp(target, 0, 1) : 0;
}
} // namespace

ThrottleControlOutput ThrottleController::direct(float throttleTarget, bool automatic,
                                                  float filteredAirspeed) {
  ThrottleControlOutput out{};
  const float stick = stickValue(throttleTarget);
  out.throttleCommand = automatic && idle(stick) ? 0.0f : stick;
  out.filteredAirspeed = filteredAirspeed;
  return out;
}

ThrottleControlOutput ThrottleController::update(float throttleTarget, bool automatic, uint32_t epoch,
                                                 const AirspeedSample &sample) {
  using namespace ControlParameters;
  const float stick = stickValue(throttleTarget);
  const bool sameLoop = active && epoch == lastEpoch;
  const bool restart = !sameLoop || (!sample.held && !sample.intervalUs);
  lastEpoch = epoch;
  // 旧值只允许维持已启用的控速，不能在切模式或回低后重新接管油门。
  active = automatic && !idle(stick) && sample.valid && (!sample.held || sameLoop) && validParameters();
  if (!active || restart || Ki_airspeed == 0) integral = 0;
  if (!active) return direct(stick, automatic, sample.valid ? sample.value : 0.0f);

  ThrottleControlOutput out{};
  out.speedControlActive = true;
  out.filteredAirspeed = sample.value;
  out.airspeedTarget = targetSpeed(stick);
  out.airspeedError = out.airspeedTarget - sample.value;
  const float base = throttle_cruise + Kp_airspeed * out.airspeedError;
  if (!restart && !sample.held && Ki_airspeed != 0) {
    const float dt = sample.intervalUs * 1.e-6f;
    const float candidate = clamp(integral + Ki_airspeed * out.airspeedError * dt, -0.3f, 0.3f);
    // 饱和时只允许积分往退出饱和的方向变化。
    if ((base + candidate <= 1 || candidate < integral) &&
        (base + candidate >= 0 || candidate > integral)) integral = candidate;
  }
  out.integralTerm = integral;
  out.throttleCommand = clamp(base + integral, 0, 1);
  return out;
}
