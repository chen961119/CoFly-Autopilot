// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：调度真实 Serial3/Serial5 上下行阶段，初始化和调用新基线链路对象。ARM 必须先完成；TX 只调用原发送函数，是否到期仍由原节流决定；VERIFY 核对实际收到的原始帧。新会话先静默排空再复位。
// CoFly HIL NEW | 2026-10-21 v1.0
// CoFly HIL N10 | Nonblocking hardware phase service; same Serial3/5 and original link objects.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_serial_phase.h"
#include "hil/hil_topology.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "config/aircraft_config.h"
#include "config/serial_config.h"
#include <Arduino.h>
namespace {
// [HIL UART 2026-10-28 v2.2] Teensy Serial3/5 默认 TX 环为40格，仅39字节可用。
// 新实飞命令帧为40字节；整帧非阻塞提交检查不能靠等待/去掉检查绕过。
// 每口增加64字节、静态终身存储，默认可用量变为103；不改协议或普通固件。
// 仅在启动时、无会话和待发送字节时绑定，不能在每步/新会话中重绑（会清空环索引）。
uint8_t txStorage3[64] = {}, txStorage5[64] = {};
bool quiet=true,receiving=false,quietSeen=false;uint32_t quietSince=0;int capacity3=0,capacity5=0;
uint8_t localMask(){return aircraftId()==1?3:(aircraftIsLeft()?1:2);}
Hil::LinkKind receiveKind=Hil::LinkKind::Sensor;
bool activeInputAvailable(){
  if(aircraftIsSingle())return false;
  const bool child=Hil::children(aircraftId())!=0;
  return ((child||aircraftIsRight())&&LeftLinkSerial.available()) ||
         ((child||aircraftIsLeft())&&RightLinkSerial.available());
}
}
// 输入：无；输出：原921600/8N1串口与扩容后的空环基准；不写EEPROM/SD。
// 接收缓存和物理线保持不变；后续容量不足/短写仍由原发送钩子报错。
void hilBeginPhysicalSerial(){
  if(aircraftIsSingle())return;
  beginInteraircraftLinks();
  LeftLinkSerial.addMemoryForWrite(txStorage3,sizeof(txStorage3));
  RightLinkSerial.addMemoryForWrite(txStorage5,sizeof(txStorage5));
  capacity3=LeftLinkSerial.availableForWrite();
  capacity5=RightLinkSerial.availableForWrite();
}
void hilBeginQuiescence(){quiet=true;quietSeen=false;receiving=false;Hil::serialDisarm();}
bool hilSerialQuiescent(uint32_t stamp){
  if(aircraftIsSingle())return true;
  bool drained=false;for(unsigned i=0;i<128&&LeftLinkSerial.available();++i){LeftLinkSerial.read();drained=true;}
  for(unsigned i=0;i<128&&RightLinkSerial.available();++i){RightLinkSerial.read();drained=true;}
  // Verified against Teensy 4.1 core: Serial3=LPUART2, Serial5=LPUART8.
  // TC plus empty software TX rings avoids a potentially unbounded flush().
  const bool idle=(IMXRT_LPUART2.STAT&LPUART_STAT_TC)&&(IMXRT_LPUART8.STAT&LPUART_STAT_TC)&&
    LeftLinkSerial.availableForWrite()==capacity3&&RightLinkSerial.availableForWrite()==capacity5&&
    !LeftLinkSerial.available()&&!RightLinkSerial.available();
  if(drained||!idle){quietSeen=false;return false;}
  if(!quietSeen){quietSeen=true;quietSince=stamp;}
  return uint32_t(stamp-quietSince)>=2;
}
void hilResetSerialBindings(){
  initializeCommandLinks();initializeSensorLinks();Hil::serialClearAll();
  if(CommandLinks::left)Hil::serialRegister(Hil::LinkKind::Command,CommandLinks::left,1);
  if(CommandLinks::right)Hil::serialRegister(Hil::LinkKind::Command,CommandLinks::right,2);
  if(SensorLinks::left)Hil::serialRegister(Hil::LinkKind::Sensor,SensorLinks::left,1);
  if(SensorLinks::right)Hil::serialRegister(Hil::LinkKind::Sensor,SensorLinks::right,2);
  if(!aircraftConfigurationValid())Hil::serialFault(Hil::SerialFault::UnknownLink);
  quiet=false;receiving=false;
}
bool hilBeginSerialStep(){
  if(activeInputAvailable()){Hil::serialFault(Hil::SerialFault::Unexpected);return false;}
  Hil::serialBeginStep();receiving=false;return true;
}
void hilServiceSerial(){
  if(quiet)return;
  if(receiving){if(receiveKind==Hil::LinkKind::Sensor)receiveSensorData();else receiveCommandData();}
  else if(activeInputAvailable())Hil::serialFault(Hil::SerialFault::Unexpected);
}
void hilArmReceive(Hil::Action a){receiveKind=a==Hil::Action::ArmUp?Hil::LinkKind::Sensor:Hil::LinkKind::Command;
  Hil::serialArmRx(receiveKind,localMask());receiving=true;}
Hil::Evidence hilTransmitPhase(Hil::Action a){const auto k=a==Hil::Action::TxUp?Hil::LinkKind::Sensor:Hil::LinkKind::Command;
  Hil::serialArmTx(k,localMask());
  if(a==Hil::Action::TxUp)forwardReceivedChildSensors();else{
    if(CommandLinks::left)CommandLinks::left->sendPreparedChildCommands();
    if(CommandLinks::right)CommandLinks::right->sendPreparedChildCommands();}
  return Hil::serialEvidence(k);
}
bool hilVerifyReceive(Hil::Action a,uint8_t mask,const uint32_t hashes[2],bool&complete,Hil::Evidence&e){
  const auto k=a==Hil::Action::VerifyUp?Hil::LinkKind::Sensor:Hil::LinkKind::Command;
  bool valid=Hil::serialVerify(k,mask,hashes,complete);if(complete){receiving=false;if(activeInputAvailable()){Hil::serialFault(Hil::SerialFault::ExtraFrame);valid=false;}}
  e=Hil::serialEvidence(k);return valid;
}
void hilStopSerial(){Hil::serialDisarm();receiving=false;quiet=true;quietSeen=false;}
#endif
