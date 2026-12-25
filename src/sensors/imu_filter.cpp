#include "math/units.h"
#include "sensors/imu_sampling.h"
#include "sensors/sensor_calibration.h"
#include "sensors/imu_internal.h"

// 将 IMU 的读数映射到控制与日志共用的机体坐标系。
void updateSensorMeasurements(bool reset) {
  ang_vel[0] = -imuGyro[0];
  ang_vel[1] = imuGyro[1];
  ang_vel[2] = -imuGyro[2];
  acc[0] = -imuAccel[0];
  acc[1] = imuAccel[1];
  acc[2] = imuAccel[2];
  if (reset) initializeControlFilters(Imu::gyroHz);
  updateAngularVelocityFilters();
}

// The IMU task owns the measurement arrays and publishes only after the full batch.
// The two converters run on independent clocks. Place their last samples at
// the batch boundary and hold each filtered gravity estimate between updates.
void Imu::filterBatch(const RawBatch &batch) {
  static PX4LowPassFilter2p acceleration[3];
  static bool haveAccel = false, accelPending = false, resetGyro = true;
  if (batch.discontinuity) {
    haveAccel = accelPending = false;
    resetGyro = true;
    for (auto &f : acceleration) f.set_cutoff_frequency(accelHz, 100);
  }
  const auto bias = currentImuCalibration();
  constexpr float inv_acc_lsb = 1.0f / float(accelLsbPerG);
  constexpr float inv_gyr_lsb = 1.0f / float(gyroLsbPerDps);
  constexpr float step = 1.0f / gyroHz;
  unsigned a = 0;
  auto filterAccelThrough = [&](unsigned gyroRemaining) {
    while (a < batch.accelCount && (batch.accelCount - 1 - a) * gyroHz >= gyroRemaining * accelHz) {
      const auto v = mapAxes(batch.accels[a++]);
      float values[] = {Units::acceleration(v.x * inv_acc_lsb - bias.accBias[0]),
                        Units::acceleration(v.y * inv_acc_lsb - bias.accBias[1]),
                        Units::acceleration(v.z * inv_acc_lsb - bias.accBias[2])};
      for (unsigned i = 0; i < 3; ++i) {
        if (!haveAccel) acceleration[i].reset(values[i]);
        values[i] = acceleration[i].apply(values[i]);
      }
      imuAccel[0] = values[0]; imuAccel[1] = values[1]; imuAccel[2] = values[2];
      haveAccel = accelPending = true;
    }
  };
  // Independent FIFOs: consume accel-only data, but never invent a gyro
  // update, advance the attitude integrator or overwrite the published rate.
  if (!batch.gyroCount) {
    filterAccelThrough(0);
    return;
  }
  for (unsigned g = 0; g < batch.gyroCount; ++g) {
    const bool reset = resetGyro;
    resetGyro = false;
    filterAccelThrough(batch.gyroCount - 1 - g);
    const auto v = mapAxes(batch.gyros[g]);
    const float gx = v.x * inv_gyr_lsb - bias.gyroBias[0];
    const float gy = v.y * inv_gyr_lsb - bias.gyroBias[1];
    const float gz = v.z * inv_gyr_lsb - bias.gyroBias[2];
    imuGyro[0] = Units::toRadians(gx);
    imuGyro[1] = Units::toRadians(gy);
    imuGyro[2] = Units::toRadians(gz);
    const bool correct = haveAccel && (batch.accelCount || accelPending);
    Madgwick6DOF(gx, gy, gz, correct ? Units::gravityUnits(imuAccel[0]) : 0,
                 correct ? Units::gravityUnits(imuAccel[1]) : 0,
                 correct ? Units::gravityUnits(imuAccel[2]) : 0, step);
    updateSensorMeasurements(reset);
    updateAngularAccelerationWithDt(reset ? 0 : step);
  }
  accelPending = false;
}

// 直接读取用于上电和标定，转轴与批量路径共用同一映射。
bool readImuCalibrationSample(float values[6]) {
  Imu::RawAxes a, g;
  if (!Imu::readDirect(a, g, true)) return false;
  const auto accel = Imu::mapAxes(a);
  const auto gyro = Imu::mapAxes(g);
  values[0] = accel.x / Imu::accelLsbPerG;
  values[1] = accel.y / Imu::accelLsbPerG;
  values[2] = accel.z / Imu::accelLsbPerG;
  values[3] = gyro.x / Imu::gyroLsbPerDps;
  values[4] = gyro.y / Imu::gyroLsbPerDps;
  values[5] = gyro.z / Imu::gyroLsbPerDps;
  return true;
}

bool readImuMeasurements() {
  Imu::RawAxes a, g;
  if (!Imu::readDirect(a, g, false)) return false;
  const auto accel = Imu::mapAxes(a);
  const auto gyro = Imu::mapAxes(g);
  const auto bias = currentImuCalibration();
  const int32_t acceleration[] = {accel.x, accel.y, accel.z};
  const int32_t rate[] = {gyro.x, gyro.y, gyro.z};
  for (unsigned i = 0; i < 3; ++i) {
    imuAccel[i] = Units::acceleration(acceleration[i] * (1.0f / float(Imu::accelLsbPerG)) - bias.accBias[i]);
    imuGyro[i] = Units::toRadians(rate[i] * (1.0f / float(Imu::gyroLsbPerDps)) - bias.gyroBias[i]);
  }
  return true;
}

void updateInertialSensors() {
  if (!readImuMeasurements()) return;
  Madgwick();
  updateSensorMeasurements();
  getAngularACC();
}
