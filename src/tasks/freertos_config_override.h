#pragma once

// FreeRTOSConfig.h loads this project override in the kernel as well as the app.
// The selected Teensy port has one core and configUSE_TRACE_FACILITY enabled.
#define COFLY_FREERTOS_CONFIG_LOADED 1
// Keep the full AirspeedBasedControl name and its terminating NUL in every TCB.
#undef configMAX_TASK_NAME_LEN
#define configMAX_TASK_NAME_LEN 21
#include "diagnostics/rtos_trace.h"
#if COFLY_RTOS_TRACE && !COFLY_BUILD_HIL
#if configUSE_TRACE_FACILITY != 1
#error "The trace file needs uxTCBNumber"
#endif
// CFT1 stores a 16-byte prefix. The trace reader expands known task names.
#define COFLY_TRACE_TASK(kind, tcb, name) \
    coflyTraceEvent((kind), (tcb)->uxTCBNumber, (tcb)->uxPriority, (name))
#define traceTASK_CREATE(tcb) COFLY_TRACE_TASK(CF_CREATE, tcb, (tcb)->pcTaskName)
#define traceTASK_DELETE(tcb) COFLY_TRACE_TASK(CF_DELETE, tcb, 0)
#define traceMOVED_TASK_TO_READY_STATE(tcb) COFLY_TRACE_TASK(CF_READY, tcb, 0)
#define traceTASK_SWITCHED_IN() COFLY_TRACE_TASK(CF_IN, pxCurrentTCB, 0)
// A task that stays on its ready list may resume without a new READY event.
// This also covers voluntary yield. Do not attribute a cause to the switch.
#define traceTASK_SWITCHED_OUT() \
    COFLY_TRACE_TASK(listLIST_ITEM_CONTAINER(&pxCurrentTCB->xStateListItem) == \
                     &pxReadyTasksLists[pxCurrentTCB->uxPriority] ? CF_RUNNABLE : CF_BLOCKED, \
                     pxCurrentTCB, 0)
#endif
