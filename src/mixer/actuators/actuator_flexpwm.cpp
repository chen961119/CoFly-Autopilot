#if !COFLY_BUILD_HIL

#include "mixer/actuators/actuator_flexpwm.h"
#include "mixer/actuators/actuator_pwm_limits.h"
#include <Arduino.h>
#include <util/atomic.h>

#if !defined(ARDUINO_TEENSY41)
#error "Check the FlexPWM modules and pin mux before changing boards."
#endif

namespace ActuatorFlexPwm {
namespace {
constexpr unsigned frequencyHz = 200;
constexpr unsigned periodUs = 1000000u / frequencyHz;
constexpr unsigned pwm4Mask = 1u << 2;                  // 2A、2B：左右副翼
constexpr unsigned pwm2Mask = (1u << 0) | (1u << 1) | (1u << 2); // 0A、1A、2A：升降、油门、方向
static_assert(PWM_SERVO_ATTACH_MAX_US < periodUs / 2, "Reserve the second half for low output");

// Teensy 的四个子模块共用总线时钟，analogWriteFrequency 设置相同的分频和周期。
uint16_t pulseTicks(int us, uint32_t periodTicks) {
  if (us < PWM_SERVO_ATTACH_MIN_US) us = PWM_SERVO_ATTACH_MIN_US;
  if (us > PWM_SERVO_ATTACH_MAX_US) us = PWM_SERVO_ATTACH_MAX_US;
  return (us * periodTicks + periodUs / 2) / periodUs;
}

bool pendingLoad() {
  return (IMXRT_FLEXPWM4.MCTRL & FLEXPWM_MCTRL_LDOK(pwm4Mask)) ||
         (IMXRT_FLEXPWM2.MCTRL & FLEXPWM_MCTRL_LDOK(pwm2Mask));
}

bool inLowWindow(unsigned count, unsigned periodTicks) {
  return count >= periodTicks / 2 && count < 3 * periodTicks / 4;
}
}  // namespace

void write(const float (&pulseUs)[5]) {
  auto &pwm4 = IMXRT_FLEXPWM4;
  auto &pwm2 = IMXRT_FLEXPWM2;
  const uint32_t periodTicks = pwm4.SM[2].VAL1 + 1u;
  uint16_t ticks[5];
  for (unsigned i = 0; i < 5; ++i) {
    ticks[i] = pulseTicks(static_cast<int>(pulseUs[i]), periodTicks);
  }

  // 混控完成后只更新影子寄存器。每帧重载时取最后一组脉宽。
  // 引脚 2、3 共用一个计数器，须同时提交 VAL3 和 VAL5。
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    pwm4.MCTRL |= FLEXPWM_MCTRL_CLDOK(pwm4Mask);
    pwm2.MCTRL |= FLEXPWM_MCTRL_CLDOK(pwm2Mask);
    pwm4.SM[2].VAL3 = ticks[0];
    pwm4.SM[2].VAL5 = ticks[1];
    pwm2.SM[0].VAL3 = ticks[2];
    pwm2.SM[1].VAL3 = ticks[3];
    pwm2.SM[2].VAL3 = ticks[4];
    pwm4.MCTRL |= FLEXPWM_MCTRL_LDOK(pwm4Mask);
    pwm2.MCTRL |= FLEXPWM_MCTRL_LDOK(pwm2Mask);
  }
}

bool begin(const float (&trimUs)[5]) {
  for (unsigned pin = 2; pin <= 6; ++pin) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  // Teensy 核心已设置独立 A/B 输出、INIT = VAL2 = VAL4 = 0、整周期重载。
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    analogWriteFrequency(2, frequencyHz);  // 引脚 3 与 2 共用 FlexPWM4.2
    analogWriteFrequency(4, frequencyHz);
    analogWriteFrequency(5, frequencyHz);
    analogWriteFrequency(6, frequencyHz);
  }
  elapsedMicros started;
  while (pendingLoad()) {
    if (started > 2 * periodUs) return false;
  }
  write(trimUs);
  auto &pwm4 = IMXRT_FLEXPWM4;
  auto &pwm2 = IMXRT_FLEXPWM2;
  pwm4.OUTEN |= FLEXPWM_OUTEN_PWMA_EN(pwm4Mask) | FLEXPWM_OUTEN_PWMB_EN(pwm4Mask);
  pwm2.OUTEN |= FLEXPWM_OUTEN_PWMA_EN(pwm2Mask);

  // 保持 GPIO 低电平，等全部配平生效后再接通，避免上电首脉冲被截短。
  const unsigned ticks = pwm4.SM[2].VAL1 + 1u;
  while (started < 4 * periodUs) {
    if (pendingLoad()) continue;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      if (inLowWindow(pwm4.SM[2].CNT, ticks) && inLowWindow(pwm2.SM[0].CNT, ticks) &&
          inLowWindow(pwm2.SM[1].CNT, ticks) && inLowWindow(pwm2.SM[2].CNT, ticks)) {
        CORE_PIN2_CONFIG = 1;  // GPIO_EMC_04
        CORE_PIN3_CONFIG = 1;  // GPIO_EMC_05
        CORE_PIN4_CONFIG = 1;  // GPIO_EMC_06
        CORE_PIN5_CONFIG = 1;  // GPIO_EMC_08
        CORE_PIN6_CONFIG = 2;  // GPIO_B0_10
        return true;
      }
    }
  }
  return false;
}
}  // namespace ActuatorFlexPwm
#endif
