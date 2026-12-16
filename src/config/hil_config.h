// [HIL UART 2026-10-28 v2.2] HIL专用TX扩容。Firmware 仅用于标识构建版本。
// [HIL CFG 2026-10-28 v2.0] 配置阶段显式参数读写/EEPROM机号保存；会话期冻结配置和OLED。Firmware=0x26102804；2ms/10ms与控制核心不变。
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
constexpr uint32_t Schema = 0x43460002u;
// [HIL OBS 2026-10-28 v1.0] 新增USB只读遥测/SD日志，PC同步更新身份；线协议布局不变。
constexpr uint32_t Firmware = 0x26102804u;
// Wall-clock limits, independent of the simulation clock.
constexpr uint32_t OperationTimeoutMs = 10000;
constexpr uint32_t IdleTimeoutMs = 120000;
constexpr uint16_t BoardPort = 14551, PcPort = 14550;
constexpr uint8_t PcIp[4] = {192,168,10,1};
constexpr uint8_t Netmask[4] = {255,255,255,0};
}
