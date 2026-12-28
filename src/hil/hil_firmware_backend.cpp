// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：连接纯 Session 与新实飞功能核心的薄桥接：描述参数、静默、复位、注入、分阶段串口、一次控制计算和停止。这里不实现控制算法；每次 RUN 的唯一计算许可由 Session 管理。
// CoFly HIL NEW | 2026-10-21 v1.0
// New thin adapter between pure session state machine and original flight functionality.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_firmware_backend.h"
#include "hil/hil_runtime.h"
#include "hil/hil_profile.h"
#include "hil/hil_virtual_params.h"
#include "hil/hil_output.h"
#include "parameters/parameter_service.h"
#include "hil/hil_control_lifecycle.h"
#include "hil/hil_serial_phase.h"
void HilFirmwareBackend::describe(uint8_t*p){hilDescribeProfile(p);}
uint16_t HilFirmwareBackend::importChunk(const Hil::Decoded&d){return Hil::receiveParameters(d);}
uint16_t HilFirmwareBackend::tune(const Hil::Decoded&d){return Hil::tuneParameter(d);}
#if !defined(COFLY_BUILD_SIL)
const uint8_t *HilFirmwareBackend::usbRequest(bool poll, bool acknowledged, uint8_t result, bool saveFailed){
  return hilUsbParameterExchange(poll, acknowledged, result, saveFailed);
}
#endif
bool HilFirmwareBackend::importPending()const{return Hil::parametersPending();}
bool HilFirmwareBackend::canStartSession()const{return hilProfileReady()&&hilParameterStartReady();}
void HilFirmwareBackend::beginQuiescence(){hilBeginQuiescence();}
bool HilFirmwareBackend::quiescent(uint32_t n){return hilSerialQuiescent(n);}
void HilFirmwareBackend::resetControl(){hilResetSerialBindings();hilResetSharedControl();}
bool HilFirmwareBackend::prepare(const Hil::State&s,uint32_t k,bool){return hilBeginSerialStep()&&Hil::prepareImu(s,k);}
void HilFirmwareBackend::serviceSerial(){hilServiceSerial();}
void HilFirmwareBackend::armReceive(Hil::Action a){hilArmReceive(a);}
Hil::Evidence HilFirmwareBackend::transmit(Hil::Action a){return hilTransmitPhase(a);}
bool HilFirmwareBackend::verifyReceive(Hil::Action a,uint8_t m,const uint32_t h[2],bool&c,Hil::Evidence&e){return hilVerifyReceive(a,m,h,c,e);}
bool HilFirmwareBackend::run(uint16_t p[5]){return Hil::runStep(p);}
uint16_t HilFirmwareBackend::resultStatus()const{return hilVirtualOutputLocked()?1u:0u;}
uint16_t HilFirmwareBackend::fault()const{return uint16_t(Hil::serialLastFault());}
void HilFirmwareBackend::stop(){hilStopSerial();hilSetVirtualOutputPermit(false);Hil::restoreParameters();}
#endif
