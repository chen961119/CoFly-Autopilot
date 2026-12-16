// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：挂载 SD 只读加载新参数表/按名称索引及原迁移读取策略，禁止 EEPROM/SD 回写和原保存命令轮询。HIL NODE 仅在网络启动前覆盖 RAM 身份，不持久化。
// CoFly HIL NEW | 2026-10-21 v1.0
#pragma once
#include "parameters/parameter_service.h"
#include <stdint.h>
void hilLoadReadOnlyProfile();
bool hilProfileRegistryValid();bool hilProfileReady();
bool hilSetExplicitRamIdentity(unsigned id);
void hilDescribeProfile(uint8_t out[64]);
