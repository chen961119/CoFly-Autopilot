#pragma once
#include "config/flight_config.h"

#if COFLY_RTOS_TRACE && !COFLY_BUILD_HIL
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum {
  CF_CREATE = 1, CF_READY, CF_IN, CF_RUNNABLE, CF_BLOCKED, CF_DELETE, CF_GAP, CF_END
};
void coflyTraceEvent(uint32_t event, uint32_t task, uint32_t priority, const char *name);
#ifdef __cplusplus
}
namespace RtosTrace {
// Only Storage accesses the card. Called once per boot, on service and on flush.
void open(bool sdReady, unsigned logNumber);
void service();
void finish();
bool active();
bool failed();
uint32_t dropped();
}
#endif
#endif
