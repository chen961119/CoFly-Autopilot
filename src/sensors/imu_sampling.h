#pragma once
#include "sensors/imu_config.h"
#include <stdint.h>

namespace Imu {
#if defined(USE_BMI088_SPI)
constexpr unsigned calibrationReadsPerPoll = 8;
constexpr unsigned gyroHz = 2000;
constexpr unsigned accelHz = 1600;
// Size for the complete hardware FIFOs, even if a scheduled read is late.
constexpr unsigned gyroCapacity = 100;
constexpr unsigned accelFifoBytes = 1024;
constexpr unsigned accelCapacity = accelFifoBytes / 7; // header + XYZ
#else
// I2C 两个器件都在每次 2 ms 调度时读取一组完整的六轴数据。
constexpr unsigned calibrationReadsPerPoll = 1;
constexpr unsigned gyroHz = 500, accelHz = 500;
constexpr unsigned gyroCapacity = 1, accelCapacity = 1;
#endif

struct RawAxes { int16_t x, y, z; };
// 校准和运行都先按安装方向转轴。取负前扩展，避免 -32768 溢出。
struct BodyAxes { int32_t x, y, z; };
inline BodyAxes mapAxes(RawAxes raw) {
#if defined(USE_BMI088_SPI)
  return {raw.y, -int32_t(raw.x), raw.z};
#else
  return {raw.x, raw.y, raw.z};
#endif
}

struct RawBatch {
  RawAxes gyros[gyroCapacity], accels[accelCapacity];
  uint32_t readCycles, sampleUs; // Host time at the start of the read.
  uint8_t gyroCount, accelCount;
  bool discontinuity;
};

enum class ReadResult { Empty, Ready, Reset };
bool initialize();
void startSampling();
bool readDirect(RawAxes &accel, RawAxes &gyro, bool verifyId);
ReadResult readBatch(RawBatch &batch);
void filterBatch(const RawBatch &batch);
} // namespace Imu
