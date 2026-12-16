// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：调度真实 Serial3/Serial5 上下行阶段，初始化和调用新基线链路对象。ARM 必须先完成；TX 只调用原发送函数，是否到期仍由原节流决定；VERIFY 核对实际收到的原始帧。新会话先静默排空再复位。
// CoFly HIL NEW | 2026-10-21 v1.0
#pragma once
#include "hil/hil_serial_hooks.h"
void hilBeginPhysicalSerial();
void hilBeginQuiescence();bool hilSerialQuiescent(uint32_t nowMs);
void hilResetSerialBindings();bool hilBeginSerialStep();
void hilServiceSerial();void hilArmReceive(Hil::Action);
Hil::Evidence hilTransmitPhase(Hil::Action);
bool hilVerifyReceive(Hil::Action,uint8_t mask,const uint32_t hashes[2],bool&complete,Hil::Evidence&);
void hilStopSerial();
