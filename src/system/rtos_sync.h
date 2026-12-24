#pragma once

#include <FreeRTOS.h>
#include <task.h>

// Task context only. Protect short copies on the single-core RT1062.
class TaskCriticalSection {
public:
#if COFLY_BUILD_HIL
  // The lockstep firmware has no running FreeRTOS scheduler.
  TaskCriticalSection() = default;
#else
  TaskCriticalSection() { taskENTER_CRITICAL(); }
  ~TaskCriticalSection() { taskEXIT_CRITICAL(); }
#endif
  TaskCriticalSection(const TaskCriticalSection &) = delete;
  TaskCriticalSection &operator=(const TaskCriticalSection &) = delete;
};
