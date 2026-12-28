// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：连接纯 Session 与新实飞功能核心的薄桥接：描述参数、静默、复位、注入、分阶段串口、一次控制计算和停止。这里不实现控制算法；每次 RUN 的唯一计算许可由 Session 管理。
// CoFly HIL NEW | 2026-10-21 v1.0
#pragma once
#include "hil/hil_session.h"
class HilFirmwareBackend final:public Hil::Backend {
public:
 uint16_t tune(const Hil::Decoded& d) override;
#if !defined(COFLY_BUILD_SIL)
 const uint8_t *usbRequest(bool poll, bool acknowledged, uint8_t result, bool saveFailed) override;
#endif
 void describe(uint8_t p[64])override;
 uint16_t importChunk(const Hil::Decoded&)override;
 bool importPending()const override;
 bool canStartSession()const override;
 void beginQuiescence()override;bool quiescent(uint32_t)override;
 void resetControl()override;bool prepare(const Hil::State&,uint32_t,bool)override;
 void serviceSerial()override;void armReceive(Hil::Action)override;
 Hil::Evidence transmit(Hil::Action)override;
 bool verifyReceive(Hil::Action,uint8_t,const uint32_t[2],bool&,Hil::Evidence&)override;
 bool run(uint16_t[5])override;uint16_t resultStatus()const override;
 uint16_t fault()const override;void stop()override;
};
