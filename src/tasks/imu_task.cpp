#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "tasks/flight_tasks.h"
#include "tasks/scheduler.h"
#include "system/flight_enabled.h"
#include "imu/imu_sampling.h"
#include "sensors/sensor_calibration.h"
#include "control/control_pipeline.h"
#include "links/interaircraft_comm.h"
#include <Arduino.h>

// 处理本次 FIFO 中的全部样本。只有新陀螺仪数据才会触发控制。
void FlightTasks::imu(Imu::RawBatch &batch, ImuPipelineStats &stats) {
  bool ready = false;
  const auto result = Imu::readBatch(batch);
  if (result == Imu::ReadResult::Ready) {
    const uint32_t now = millis();
    if (batch.gyroCount) stats.gyroMs = now;
    if (batch.accelCount) stats.accelMs = now;
    stats.gyroSamples += batch.gyroCount;
    stats.accelSamples += batch.accelCount;
    Imu::filterBatch(batch);
    ready = batch.gyroCount != 0;
  } else if (result == Imu::ReadResult::Reset) {
    ++stats.fifoResets;
  }
  if (ready && controlEnabled()) {
    const uint32_t work = publishImuWork(batch.readCycles, batch.sampleUs);
    stats.sampleUs = batch.sampleUs;
    stats.publishUs = micros();
    ++stats.publications;
    if (publishLocalImuState()) notifyLinks();
    notifyControllers(work);
  }
  pollImuCalibration();
}
#endif
