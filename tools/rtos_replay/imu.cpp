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
  if (!steps) {
    for (unsigned i = 0; i < 3; ++i) assert(ang_vel_filtered[i] == ang_vel[i]);
  }
  ++steps;
}
bool Imu::readDirect(RawAxes &a, RawAxes &g, bool) {
  if (failRead) return false;
  a = acceleration;
  g = rate;
  return true;
}

static void checkGradient() {
  const float step = 1.0f / Imu::gyroHz;
  // Level and stationary: zero correction must leave a finite unit quaternion.
  for (unsigned i = 0; i < 100; ++i)
    Madgwick6DOF(0, 0, 0, 0, 0, 1, step);
  assert(std::abs(quat[0] - 1.f) < 1.e-6f);
  assert(quat[1] == 0 && quat[2] == 0 && quat[3] == 0);
  // A zero gradient must not suppress integration of measured yaw rate.
  Madgwick6DOF(0, 0, 90, 0, 0, 1, step);
  assert(std::abs(quat[3] - Units::toRadians(45.f) * step) < 1.e-7f);
  // Both signs must still correct even when the unscaled square underflows.
  for (float tilt : {1.e-4f, 1.e-25f, -1.e-25f}) {
    quat[0] = 1; quat[1] = quat[2] = quat[3] = 0;
    Madgwick6DOF(0, 0, 0, 0, tilt, 1, step);
    assert(std::abs(quat[1] - std::copysign(0.04f * step, tilt)) < 1.e-8f);
  }
  quat[0] = 1; quat[1] = quat[2] = quat[3] = 0;
}

int main() {
  checkGradient();
  PX4LowPassFilter2p filter;
  filter.set_cutoff_frequency(Imu::gyroHz, 20.f);
  for (float value : {.523f, -.613f, 0.f}) {
    filter.clear();
    for (int n = 0; n < 100; ++n) assert(filter.apply(value) == value);
    const float next = filter.apply(value + 1.f);
    assert(next > value && next < value + 1.f);
  }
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
  // A fresh rate after a discontinuity must not ramp up from zero or the old rate.
  steps = 0;
  batch.discontinuity = true;
  batch.gyroCount = 1;
  batch.gyros[0] = {491, -491, 300};
  Imu::filterBatch(batch);
  batch.discontinuity = false;
  for (unsigned n = 0; n < 100; ++n) {
    Imu::filterBatch(batch);
    for (unsigned i = 0; i < 3; ++i)
      assert(std::abs(ang_vel_filtered[i] - ang_vel[i]) < 2.e-5f);
  }
  std::printf("OK %s calibration, axes, timing, Madgwick and rate filter restart\n", Imu::name);
}
