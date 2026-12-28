// USB 与 SD 共用已提交的状态。控制计算和机间串口均不等待地面站。
#pragma once
#include "hil/hil_session.h"
#include <stddef.h>
// 实飞字段序列化入口，实现在logger.cpp，仅HIL编译可见，不执行文件IO。
size_t formatHilFlightLog(bool header, char *buffer, size_t capacity);
void hilBeginObservation(unsigned node);
// 仅在本板首次接受COMMIT后调用；重复COMMIT/RUN不能再次入队。
// 本板接受COMMIT不等于PC已经收齐全部节点的 COMMITTED，整组结果以PC事务日志为准。
void hilObserveCommittedStep(uint32_t session, uint32_t step);
// USB由hil_entry唯一消费。这里处理遥测和查询，参数由共享参数服务处理。
bool hilQueueGroundRequest(const char *line);
// safeWindow只允许Ready/Idle/Failed：禁止在ARM/TX/VERIFY/RUN阶段做格式化与SD IO。
// USB TX每次至多128字节且受availableForWrite约束；SD底层仍可能同步阻塞，记录最长耗时。
void hilServiceObservation(const Hil::Session *session, bool safeWindow);

// [HIL CFG v2.0] 禁止参数列表与GCS帧交错；SD启动延后到身份有效后。
bool hilObservationBusy();
