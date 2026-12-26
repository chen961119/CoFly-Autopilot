#pragma once

#include <cstdint>
#include <cstring>

// 各通道软件限幅由 SD 参数 pwm_servo1_min_us/max_us 至 pwm_servo5_min_us/max_us 设置。
// 驱动范围独立于软件限幅，覆盖全部合法锁定位置（绝对 trim）。
constexpr int PWM_SERVO_ATTACH_MIN_US = 1000;
constexpr int PWM_SERVO_ATTACH_MAX_US = 2000;
constexpr bool validActuatorPwmLimits(int minimum, int maximum) {
  return PWM_SERVO_ATTACH_MIN_US <= minimum && minimum <= maximum &&
         maximum <= PWM_SERVO_ATTACH_MAX_US;
}

inline bool isFiniteActuatorPwm(float value) {
  // Release 固件启用 -ffast-math；按 float32 位型检测 NaN/Inf 才可靠。
  uint32_t bits;
  static_assert(sizeof(bits) == sizeof(value), "Expected float32 PWM value");
  std::memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7f800000u) != 0x7f800000u;
}

// 仅用于解锁后的控制输出；非有限数回退到本机锁定位置。
inline int limitActuatorPwm(float value, int minimum, int maximum, int invalidValue) {
  if (!isFiniteActuatorPwm(value)) return invalidValue;
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return static_cast<int>(value);
}
