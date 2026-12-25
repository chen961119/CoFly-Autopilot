#include "config/flight_config.h"
#if defined(USE_MPU6050_I2C) || defined(USE_ICM42688P_I2C)
#include "sensors/imu_sampling.h"
#include <Arduino.h>
#include <Wire.h>

namespace Imu {
namespace {
// InvenSense RM-MPU-6000A-00 and TDK DS-000347, register bank 0.
// Both return big-endian XYZ. MPU6050 inserts temperature before the gyro.
#if defined(USE_MPU6050_I2C)
constexpr uint8_t address = 0x68, whoAmI = 0x68;
constexpr uint8_t dataReg = 0x3b, gyroOffset = 8;
#elif defined(USE_ICM42688P_I2C)
constexpr uint8_t address = 0x69, whoAmI = 0x47;
constexpr uint8_t dataReg = 0x1f, gyroOffset = 6;
#endif
bool restart = true;

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t reg, uint8_t *data, uint8_t size) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, size) != size)
    return false;
  for (unsigned i = 0; i < size; ++i) data[i] = Wire.read();
  return true;
}

bool identified() {
  uint8_t id;
  return readRegisters(0x75, &id, 1) && id == whoAmI;
}

int16_t axis(const uint8_t *p) {
  return static_cast<int16_t>((uint16_t(p[0]) << 8) | p[1]);
}

RawAxes unpack(const uint8_t *p) {
  return {axis(p), axis(p + 2), axis(p + 4)};
}
} // namespace

bool initialize() {
  Wire.begin();
  Wire.setClock(400000);
  delay(100);
  if (!identified()) return false;
  static_assert(gyroHz == 500 && accelHz == 500, "Update the I2C sample rate registers");
#if defined(USE_MPU6050_I2C)
  if (!writeRegister(0x6b, 0x01)) return false; // Wake, PLL on X gyro.
  delay(100);
  if (!writeRegister(0x1a, 0x02) || // DLPF on, 1 kHz sample clock
      !writeRegister(0x19, 0x01) || // 1 kHz / (1 + 1)
      !writeRegister(0x1b, gyroRange << 3) ||
      !writeRegister(0x1c, accelRange << 3)) return false;
#elif defined(USE_ICM42688P_I2C)
  if (!writeRegister(0x4f, 0x0f) || // +/-2000 deg/s, 500 Hz
      !writeRegister(0x50, 0x0f) || // +/-16 g, 500 Hz
      !writeRegister(0x4e, 0x0f)) return false; // Low noise on both sensors.
#endif
  delay(50);
  return true;
}

void startSampling() { restart = true; }

bool readDirect(RawAxes &accel, RawAxes &gyro, bool verifyId) {
  uint8_t data[gyroOffset + 6];
  if ((verifyId && !identified()) || !readRegisters(dataReg, data, sizeof(data)))
    return false;
  accel = unpack(data);
  gyro = unpack(data + gyroOffset);
  return true;
}

ReadResult readBatch(RawBatch &batch) {
  batch.readCycles = ARM_DWT_CYCCNT;
  batch.sampleUs = micros();
  if (!readDirect(batch.accels[0], batch.gyros[0], false)) {
    restart = true;
    batch.gyroCount = batch.accelCount = 0;
    return ReadResult::Empty;
  }
  batch.gyroCount = batch.accelCount = 1;
  batch.discontinuity = restart;
  restart = false;
  return ReadResult::Ready;
}
} // namespace Imu
#endif
