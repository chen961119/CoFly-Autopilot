// [HIL UART 2026-10-28 v2.2] HIL专用TX扩容。Firmware 仅用于标识构建版本。
// CoFly HIL NEW | 2026-10-21 v1.0
// CoFly HIL N19 | 2026-10-21 v1.0 | New configuration; original aircraft_config.h is unchanged.
#pragma once
#include <stdint.h>
#ifndef COFLY_BUILD_HIL
#define COFLY_BUILD_HIL 0
#endif
#if COFLY_BUILD_HIL != 0 && COFLY_BUILD_HIL != 1
#error "COFLY_BUILD_HIL must be numeric 0 or 1"
#endif
namespace HilConfig {
constexpr uint32_t StepUs = 2000;
constexpr uint32_t EpochUs = 10000;
constexpr uint32_t Schema = 0x43460003u; // 原始遥控输入和 50 Hz Logger 回传
// COMMIT extensions are negotiated by profile capabilities, not this build ID.
constexpr uint32_t Firmware = 0x26102804u;
// Wall-clock limits, independent of the simulation clock.
constexpr uint32_t OperationTimeoutMs = 10000;
constexpr uint32_t IdleTimeoutMs = 120000;
constexpr uint16_t BoardPort = 14551, PcPort = 14550;
// StopFcn may run before Simulink releases PcPort. Only ABORT uses this port.
constexpr uint16_t PcStopPort = 14552;
constexpr uint8_t PcIp[4] = {192,168,10,1};
constexpr uint8_t Netmask[4] = {255,255,255,0};
}
