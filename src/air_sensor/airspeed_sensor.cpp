#include "air_sensor/airspeed_sensor.h"
#include "air_sensor/airspeed_filter.h"

bool AirspeedSensor::readFreshPressure(float &pressure) {
  if (!readMS4525()) return false;
  pressure = MS4525_param.pressure;
  return true;
}

bool AirspeedSensor::calibrateZero() {
  // 与正常运行保持相同的总线读数节奏，避免连续快速复读造成零点偏移。
  constexpr unsigned requiredSamples = 2000000u / AirspeedSamplePeriodUs;
  constexpr uint32_t timeoutUs = 2500000u;
  constexpr unsigned maxConsecutiveShortReads = 3;
  AirspeedSchedule schedule;
  const uint32_t startedAt = micros();
  double sum = 0;
  unsigned samples = 0;
  unsigned shortReads = 0;
  for (;;) {
    const uint32_t elapsed = micros() - startedAt;
    if (elapsed >= timeoutUs) return false;
    if (schedule.poll(elapsed) == AirspeedSchedule::Action::Wait) {
      delay(1);
      continue;
    }
    float pressure;
    if (readFreshPressure(pressure)) {
      shortReads = 0;
      sum += pressure;
      if (++samples == requiredSamples) {
        const float mean = static_cast<float>(sum / samples);
        if (!finiteAirspeedValue(mean)) return false;
        MS4525_param.pressure_drift = mean;
        return true;
      }
    } else {
      shortReads = lastReadBytes == 4 ? 0 : shortReads + 1;
      if (shortReads >= maxConsecutiveShortReads) return false;
    }
  }
}
