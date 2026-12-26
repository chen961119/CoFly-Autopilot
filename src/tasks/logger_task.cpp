#include "tasks/flight_tasks.h"
#include "logger/logger.h"
#include "logger/flight_service_sample.h"
#include "storage/flight_storage.h"
#include "tasks/storage_queue.h"
#include "storage/sd_file_service.h"
#include "system/device_reboot.h"
#include <atomic>

namespace {
std::atomic<uint32_t> drops{0};
}

#if !COFLY_BUILD_HIL
// 每 20 ms 更新一次快照。即使暂停写卡，数传和诊断也能取得新样本。
void FlightTasks::logger(const ControlSample &mixed) {
  const auto &sample = sampleFlightServices(mixed);
  if (!logFileAcceptsSamples() || sdFileSessionActive() || deviceRebootPending()) return;
  if (!queueLogSample(sample)) ++drops;
}
#endif

uint32_t droppedFlightLogSamples() { return drops.load(); }
