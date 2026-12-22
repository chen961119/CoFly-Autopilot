// [HIL CFG 2026-10-28 v2.0] 配置阶段显式参数读写/EEPROM机号保存；会话期冻结配置和OLED。Firmware=0x26102802；2ms/10ms与控制核心不变。
// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：仅 COFLY_BUILD_HIL=1 进入专用 setup/loop；普通 main 的 #else 保留实飞任务原顺序。HIL仅配置阶段允许共享参数读写；不运行实飞Logger、实物传感器初始化或attachActuators。链路丢失退休会话。
// CoFly HIL NEW | 2026-10-21 v1.0
#pragma once
void hilSetup();void hilLoop();
