#include "config/flight_config.h"
#if defined(USE_BMI088_SPI)
#include "sensors/imu_sampling.h"
#include <Arduino.h>
#include <SPI.h>

// Bosch BMI088, BST-BMI088-DS000, sections 4.9, 5.3 and 5.5.
// The HAPS50 CAN baseboard has no INT1..4 traces. The sensor FIFOs keep
// sampling between polls, including while the scheduler runs another task.
namespace Imu {
namespace {
constexpr int CS_ACC = 10, CS_GYR = 37;
SPISettings bmiSettings(10000000, MSBFIRST, SPI_MODE3);
bool restart = true;
constexpr uint8_t gyroStatus = 0x0e, gyroFifo = 0x3f;
constexpr uint8_t accLength = 0x24, accFifo = 0x26;

void writeRegSPI(int cs, uint8_t reg, uint8_t val) {
  SPI.beginTransaction(bmiSettings);
  digitalWrite(cs, LOW);
  SPI.transfer(reg & 0x7F);
  SPI.transfer(val);
  digitalWrite(cs, HIGH);
  SPI.endTransaction();
}

void readBytes(int cs, uint8_t reg, uint8_t *data, unsigned n) {
  SPI.beginTransaction(bmiSettings);
  digitalWrite(cs, LOW);
  SPI.transfer(reg | 0x80);
  if (cs == CS_ACC) SPI.transfer(0);
  for (unsigned i = 0; i < n; ++i) data[i] = SPI.transfer(0);
  digitalWrite(cs, HIGH);
  SPI.endTransaction();
}

int16_t axis(const uint8_t *p) {
  return static_cast<int16_t>(p[0] | (uint16_t(p[1]) << 8));
}

RawAxes unpack(const uint8_t *p) {
  return {axis(p), axis(p + 2), axis(p + 4)};
}

bool unpackAccel(RawBatch &batch, const uint8_t *data, unsigned size) {
  batch.accelCount = 0;
  for (unsigned i = 0; i < size;) {
    switch (data[i++] & 0xfc) {
    case 0x84: // XYZ, ignore the two interrupt tag bits
      if (size - i < 6 || batch.accelCount >= accelCapacity) return false;
      batch.accels[batch.accelCount++] = unpack(data + i);
      i += 6;
      break;
    case 0x48: // FIFO input config
      if (size - i < 1) return false;
      ++i;
      break;
    case 0x44: // sensor time
      if (size - i < 3) return false;
      i += 3;
      break;
    default: // Includes a skip frame (0x40) or invalid header.
      return false;
    }
  }
  return true;
}

ReadResult recover() {
  startSampling();
  return ReadResult::Reset;
}
void configureRates() {
  static_assert(gyroHz == 2000 && accelHz == 1600, "Update the BMI088 register values with the ODRs");
  writeRegSPI(CS_ACC, 0x40, 0xac); // normal bandwidth, 1600 Hz
  delayMicroseconds(10);
  writeRegSPI(CS_ACC, 0x41, 0x01); // +/-6 g
  writeRegSPI(CS_GYR, 0x0f, 0x00); // +/-2000 dps
  delayMicroseconds(10);
  writeRegSPI(CS_GYR, 0x10, 0x01); // 2000 Hz, 230 Hz BW
}

} // namespace

bool initialize() {
  delay(10);

  // 1. 初始化引脚
  pinMode(CS_ACC, OUTPUT);
  pinMode(CS_GYR, OUTPUT);
  digitalWrite(CS_ACC, HIGH);
  digitalWrite(CS_GYR, HIGH);

  // 2. 启动 SPI
  SPI.begin();
  delay(100);

  // A first CS rising edge selects SPI on the accelerometer after power-up.
  digitalWrite(CS_ACC, LOW);
  delayMicroseconds(2);
  digitalWrite(CS_ACC, HIGH);
  delay(1);
  // 3. 唤醒加速度计 (必需序列)
  writeRegSPI(CS_ACC, 0x7D, 0x04); // ACC_PWR_CTRL: Active
  delay(10);
  writeRegSPI(CS_ACC, 0x7C, 0x00); // ACC_PWR_CONF: Active
  delay(10);

  configureRates();
  return true;
}

bool readDirect(RawAxes &accel, RawAxes &gyro, bool verifyId) {
  uint8_t data[6];
  if (verifyId) {
    readBytes(CS_ACC, 0x00, data, 1);
    if (data[0] != 0x1e) return false;
    readBytes(CS_GYR, 0x00, data, 1);
    if (data[0] != 0x0f) return false;
  }
  readBytes(CS_ACC, 0x12, data, 6);
  accel = unpack(data);
  readBytes(CS_GYR, 0x02, data, 6);
  gyro = unpack(data);
  return true;
}

void startSampling() {
  writeRegSPI(CS_ACC, 0x48, 0x02); // stream, keep reserved bit 1 set
  delayMicroseconds(10);
  writeRegSPI(CS_ACC, 0x49, 0x50); // accelerometer frames, reserved bit 4
  delayMicroseconds(10);
  writeRegSPI(CS_ACC, 0x7e, 0xb0); // flush accelerometer
  writeRegSPI(CS_GYR, 0x3e, 0x80); // XYZ stream, also clears gyro FIFO and overrun
  restart = true;
}

ReadResult readBatch(RawBatch &batch) {
  const uint32_t readCycles = ARM_DWT_CYCCNT;
  const uint32_t now = micros();
  uint8_t status;
  readBytes(CS_GYR, gyroStatus, &status, 1);
  if (status & 0x80) return recover();
  const unsigned count = status & 0x7f;
  if (count > gyroCapacity) return recover();

  // Snapshot both fill levels before either burst. Samples arriving during
  // the transfers belong to the next poll, regardless of the two clock phases.
  uint8_t buffer[accelFifoBytes];
  readBytes(CS_ACC, accLength, buffer, 2);
  const unsigned bytes = buffer[0] | ((buffer[1] & 0x3f) << 8); // empty is 0x8000
  if (bytes > sizeof(buffer)) return recover();
  if (bytes) readBytes(CS_ACC, accFifo, buffer, bytes);
  if (!unpackAccel(batch, buffer, bytes)) return recover();

  if (count) readBytes(CS_GYR, gyroFifo, buffer, 6 * count);
  for (unsigned i = 0; i < count; ++i) batch.gyros[i] = unpack(buffer + 6 * i);
  batch.gyroCount = count;
  if (!count && !batch.accelCount) return ReadResult::Empty;
  batch.readCycles = readCycles;
  batch.sampleUs = now;
  batch.discontinuity = restart;
  restart = false;
  return ReadResult::Ready;
}
} // namespace Imu
#endif
