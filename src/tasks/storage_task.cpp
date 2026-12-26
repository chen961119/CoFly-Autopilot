#include "tasks/flight_tasks.h"
#include "storage/flight_storage.h"
#include "tasks/storage_queue.h"
#include "storage/parameter_storage.h"
#include "storage/sd_file_service.h"
#include "diagnostics/rtos_trace.h"

// 每轮只写一份日志，之后重新检查文件请求和参数保存期限。
void FlightTasks::storage() {
#if !COFLY_BUILD_HIL
  serviceStorageFiles();
#endif
  ParameterStore::service();
#if !COFLY_BUILD_HIL
  writeNextLogSample();
#if COFLY_RTOS_TRACE
  RtosTrace::service();
#endif
#endif
}

// 合并参数保存、文件会话和追踪写盘的最近期限。新日志或显式请求可提前唤醒。
uint32_t storageDelayMs() {
  uint32_t wait = ParameterStore::nextDelayMs();
#if !COFLY_BUILD_HIL
  const uint32_t fileWait = sdIdleDelayMs();
  if (fileWait < wait) wait = fileWait;
#if COFLY_RTOS_TRACE
  if (RtosTrace::active() && wait > 20) wait = 20;
#endif
#endif

  return wait;
}
