#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "air_sensor/airspeed_sampling.h"
#include "sensors/sensor_processing.h"
#include "sensors/sensor_calibration.h"
#include "config/aircraft_config.h"
#include "parameters/control_parameters.h"
#include <Arduino.h>

bool AirSensorState::sample(bool publish, AirspeedSample &out, uint32_t &readCount) {
  DifferentialPressureReading raw{};
  if (airspeedCalibrationActive()) {
    if (publish) pollAirspeedCalibration(); // 校零仍按 50 Hz 读取压力。
    raw.timeUs = micros();
  } else {
    raw = readAirspeedSensor();
    ++readCount;
  }
  if (aircraftId() != 1) return false;
  filter.updatePressure(raw, micros(), ControlParameters::airspeed_lpf_hz);
  if (!publish) return false;
  out = filter.publish();
  return true;
}
#endif
