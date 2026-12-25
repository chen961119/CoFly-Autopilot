#pragma once

#include "config/hil_config.h"
#if !defined(COFLY_BUILD_SIL)
#include <FreeRTOS.h>
#include <task.h>
#endif

// Task context only. Protect short copies on the single-core RT1062.
class TaskCriticalSection {
public:
#if defined(COFLY_BUILD_SIL)
  // The desktop runner invokes each task synchronously.
  TaskCriticalSection() = default;
#else
  TaskCriticalSection() { taskENTER_CRITICAL(); }
  ~TaskCriticalSection() { taskEXIT_CRITICAL(); }
#endif
  TaskCriticalSection(const TaskCriticalSection &) = delete;
  TaskCriticalSection &operator=(const TaskCriticalSection &) = delete;
};
