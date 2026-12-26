#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "tasks/flight_tasks.h"
#include "telemetry/debug_print.h"
#include "telemetry/telemetry.h"
#include <Arduino.h>

// 返回下次需要服务的最短等待时间。收包或回复就绪时可提前执行。
uint32_t FlightTasks::telemetry(uint32_t &debugDue) {
  const bool debug = debugPrintsEnabled();
  if (debug && int32_t(millis() - debugDue) >= 0) {
    runDebugPrints();
    debugDue = millis() + 100;
  }
  ::telemetry();
  const uint32_t now = millis();
  const int32_t debugWait = debug ? int32_t(debugDue - now) : INT32_MAX;
  const auto wait = telemetryDelayMs(now);
  if (debugWait <= 0) return 0;
  return wait < uint32_t(debugWait) ? wait : uint32_t(debugWait);
}
#endif
