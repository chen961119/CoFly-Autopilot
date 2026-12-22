// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：不替换 Arduino 全局 micros/millis。控制 dt=0.002 s，仿真时间 k*2000 us，UART/空速新鲜度使用仿真时间+10000 us，偏置只保证 k0 可发送。网络/阶段故障超时仍读墙钟。原 system/flight_clock 文件未改。
// CoFly HIL NEW | 2026-10-21 v1.0
// CoFly HIL N08 | Same UART methods select business time; Arduino wall clock is never globally replaced.
#pragma once
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
namespace Hil {
void setStepTime(uint32_t step);
uint64_t simulationUs();
uint32_t communicationUs(); uint32_t communicationMs();
}
inline uint32_t interaircraftClockUs(){return Hil::communicationUs();}
inline uint32_t interaircraftClockMs(){return Hil::communicationMs();}
#else
#include <Arduino.h>
inline uint32_t interaircraftClockUs(){return micros();}
inline uint32_t interaircraftClockMs(){return millis();}
#endif
