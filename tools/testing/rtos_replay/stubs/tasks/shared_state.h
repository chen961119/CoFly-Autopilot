#pragma once
#include <FreeRTOS.h>

// The existing host fixtures count nesting and reject I/O inside a snapshot.
class SharedStateGuard {
public:
  SharedStateGuard() { taskENTER_CRITICAL(); }
  ~SharedStateGuard() { taskEXIT_CRITICAL(); }
  SharedStateGuard(const SharedStateGuard &) = delete;
  SharedStateGuard &operator=(const SharedStateGuard &) = delete;
};
