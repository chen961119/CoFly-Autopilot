// Exercise the flight filter, first-sample and calibration paths with the same raw input.
#include <Arduino.h>
#include <cstdio>
#include "math/units.h"
#include "sensors/imu_internal.h"
#include "sensors/imu_sampling.h"
#include "sensors/sensor_calibration.h"

float imuGyro[3], imuAccel[3], ang_vel[3], ang_vel_filtered[3], ang_acc[3], acc[3];
float dt = 0.002f;
static unsigned steps;
static bool failRead;
static const Imu::RawAxes acceleration{510, -820, 1800}, rate{-123, 456, -789};
static const CalibrationAccGyroData bias{{0.01f, 0.02f, -0.01f}, {1, 2, 3}};

CalibrationAccGyroData currentImuCalibration() { return bias; }
float invSqrt(float x) { return 1.0f / std::sqrt(x); }
void initializeAngularAccelerationFilters(float hz) { assert(hz == Imu::gyroHz); }
void getAngularACC() {}
void updateAngularAccelerationWithDt(float step) {
  assert(step == (steps ? 1.0f / Imu::gyroHz : 0));
  ++steps;
}
bool Imu::readDirect(RawAxes &a, RawAxes &g, bool) {
  if (failRead) return false;
  a = acceleration;
  g = rate;
  return true;
}

int main() {
  float raw[6];
  failRead = true;
  assert(!readImuCalibrationSample(raw) && !readImuMeasurements());
  failRead = false;
  assert(readImuCalibrationSample(raw) && readImuMeasurements());
#if defined(USE_BMI088_SPI)
  static_assert(Imu::calibrationModel == 1 && Imu::gyroHz == 2000 && Imu::accelHz == 1600);
  assert(std::abs(raw[0] - (-820.0f / 5460)) < 1e-6f);
  assert(std::abs(raw[4] - 123.0f / 16.384f) < 1e-5f);
#else
  static_assert(Imu::calibrationModel != 1 && Imu::gyroHz == 500);
  assert(std::abs(raw[0] - 510 / Imu::accelLsbPerG) < 1e-6);
  assert(std::abs(raw[4] - 456 / Imu::gyroLsbPerDps) < 1e-5);
#endif
  auto verify = [&]() {
    for (unsigned i = 0; i < 3; ++i) {
      assert(std::abs(imuAccel[i] - Units::acceleration(raw[i] - bias.accBias[i])) < 2e-5f);
      assert(std::abs(imuGyro[i] - Units::toRadians(raw[i + 3] - bias.gyroBias[i])) < 1e-5f);
    }
  };
  verify();
  Imu::RawBatch batch{};
  batch.discontinuity = true;
  batch.accelCount = 1;
  batch.accels[0] = acceleration;
  Imu::filterBatch(batch);
  assert(steps == 0);
  batch.discontinuity = false;
  batch.accelCount = 0;
  batch.gyroCount = Imu::gyroCapacity >= 3 ? 3 : 1;
  for (unsigned i = 0; i < batch.gyroCount; ++i) batch.gyros[i] = rate;
  Imu::filterBatch(batch);
  assert(steps == batch.gyroCount && ang_vel[0] == -imuGyro[0] && ang_vel[2] == -imuGyro[2]);
  verify();
  std::printf("OK %s calibration, axis mapping and filter timing\n", Imu::name);
}
