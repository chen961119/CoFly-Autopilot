// [HIL CFG 2026-10-28 v2.0] 配置阶段显式参数读写/EEPROM机号保存；会话期冻结配置和OLED。Firmware=0x26102802；2ms/10ms与控制核心不变。
// [HIL OBS 2026-10-28 v1.0] 观察副作用边界；不改变控制器、UDP布局或机间UART。
#pragma once
#include "hil/hil_session.h"
#include <stddef.h>
// 实飞字段序列化入口，实现在logger.cpp，仅HIL编译可见，不执行文件IO。
size_t formatHilFlightLog(bool header, char *buffer, size_t capacity);
void hilBeginObservation(unsigned node);
// 仅在本板首次接受COMMIT后调用；重复COMMIT/RUN不能再次入队。
// 本板接受COMMIT不等于PC已经收齐全部节点的 COMMITTED，整组结果以PC事务日志为准。
void hilObserveCommittedStep(uint32_t session, uint32_t step);
// USB由hil_entry唯一消费；这里缓存GCS读取命令；PARAM转共享配置桥，校准/重启仍禁用。
bool hilQueueGroundRequest(const char *line);
// safeWindow只允许Ready/Idle/Failed：禁止在ARM/TX/VERIFY/RUN阶段做格式化与SD IO。
// USB TX每次至多128字节且受availableForWrite约束；SD底层仍可能同步阻塞，记录最长耗时。
void hilServiceObservation(const Hil::Session *session, bool safeWindow);

// [HIL CFG v2.0] 禁止参数列表与GCS帧交错；SD启动延后到身份有效后。
bool hilObservationBusy();
