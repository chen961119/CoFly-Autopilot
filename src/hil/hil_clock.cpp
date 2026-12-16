// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：不替换 Arduino 全局 micros/millis。控制 dt=0.002 s，仿真时间 k*2000 us，UART/空速新鲜度使用仿真时间+10000 us，偏置只保证 k0 可发送。网络/阶段故障超时仍读墙钟。原 system/flight_clock 文件未改。
// CoFly HIL NEW | 2026-10-21 v1.0
// New module. Original flight_clock.cpp/.h remain byte-for-byte unchanged.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_clock.h"
#include "system/flight_clock.h"
namespace Hil {
namespace {uint64_t simulated=0;}
void setStepTime(uint32_t step){simulated=uint64_t(step)*HilConfig::StepUs;dt=float(HilConfig::StepUs)*1.0e-6f;}
uint64_t simulationUs(){return simulated;}
uint32_t communicationUs(){return uint32_t(simulated+HilConfig::EpochUs);}
uint32_t communicationMs(){return uint32_t((simulated+HilConfig::EpochUs)/1000u);}
}
#endif
