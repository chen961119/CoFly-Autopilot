// [HIL CFG 2026-10-28 v2.0] 配置阶段显式参数读写/EEPROM机号保存；会话期冻结配置和OLED。Firmware=0x26102804；2ms/10ms与控制核心不变。
// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：仅 COFLY_BUILD_HIL=1 进入专用 setup/loop；普通 main 的 #else 保留实飞任务原顺序。HIL仅配置阶段允许共享参数读写；不运行实飞Logger、实物传感器初始化或attachActuators。链路丢失退休会话。
// CoFly HIL NEW | 2026-10-21 v1.0
// CoFly HIL N07 | Dedicated orchestration; original real-flight setup/loop remain in #else.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_entry.h"
#include "hil/hil_firmware_backend.h"
#include "hil/hil_network.h"
#include "hil/hil_profile.h"
#include "hil/hil_serial_phase.h"
#include "hil/hil_observation.h"
#include "parameters/parameter_service.h"
#include "hil/hil_output.h"
#include "config/aircraft_config.h"
#include "config/serial_config.h"
#include "interface/human_interface.h"
#include "diagnostics/firmware_debug.h"
#include <Arduino.h>
#include <new>
#include <string.h>
namespace {
HilFirmwareBackend backend;
alignas(Hil::Session) uint8_t sessionStorage[sizeof(Hil::Session)];Hil::Session*session=nullptr;
  bool booted=false,wasLink=false,shownRunning=false,shownReboot=false;
  char usbLine[768]{};unsigned usbLength=0;bool usbOverflow=false;
void info(){const auto&n=hilNetStatus();USBSerial.printf("[CoFly HIL] id=%d count=%d ready=%u session=%lu next=%lu stage=%u link=%u MAC=%02x:%02x:%02x:%02x:%02x:%02x\n",
  aircraftId(),aircraftCount(),unsigned(hilProfileReady()),
  static_cast<unsigned long>(session?session->sessionId():0),static_cast<unsigned long>(session?session->nextStep():0),
  unsigned(session?session->currentStage():Hil::Stage::Idle),unsigned(n.linkUp),n.mac[0],n.mac[1],n.mac[2],n.mac[3],n.mac[4],n.mac[5]);}
void boot(){if(booted||!hilProfileReady())return;
  // [HIL OBS 2026-10-28 v1.0] SD建文件只在启动期；不初始化OLED/参数写服务。
  hilBeginObservation(unsigned(aircraftId()));
  hilBeginPhysicalSerial();session=new(sessionStorage)Hil::Session(backend,uint8_t(aircraftId()));hilNetInit(uint8_t(aircraftId()));booted=true;
  displayHilIdentity(false,parameterRebootRequired());info();}
FLASHMEM void pollUsb(){if(hilParameterServiceBusy()||hilObservationBusy())return;for(unsigned budget=0;budget<64&&USBSerial.available();++budget){char c=char(USBSerial.read());if(c=='\r')continue;
  if(c=='\n'){usbLine[usbLength]=0;
    if(usbOverflow){USBSerial.println("[HIL] command too long; no operation applied.");usbLength=0;usbOverflow=false;return;}
    if(submitHilParameterCommand(usbLine)){}
    else if(hilQueueGroundRequest(usbLine)){} // USB唯一读者，GCS/PARAM由只读观察边界分发。
    else if(!strcmp(usbLine,"HIL INFO"))info();
    else if(!booted&&usbLength==10&&!memcmp(usbLine,"HIL NODE ",9)&&usbLine[9]>='1'&&usbLine[9]<='0'+aircraftCount()){
      if(hilSetExplicitRamIdentity(unsigned(usbLine[9]-'0'))){USBSerial.println("[HIL] explicit RAM identity applied; no EEPROM/SD save.");boot();}}
    else USBSerial.println("[HIL] commands: HIL INFO; HIL NODE <id> only before network startup.");
    usbLength=0;return; // 每次只接受一条完整命令，先排空回复再接收下一条。
  }else if(usbLength<sizeof(usbLine)-1)usbLine[usbLength++]=c;else usbOverflow=true;
}}
}
FLASHMEM void hilSetup(){
  beginHumanInterfaceLinks();pinMode(32,OUTPUT);pinMode(33,OUTPUT);
  hilLoadReadOnlyProfile();
  USBSerial.printf("[CoFly HIL fw26102804] count=%d UDP lockstep; physical Servo disabled.\n", aircraftCount());
  if(!hilProfileRegistryValid())USBSerial.println("[HIL] invalid parameter registry/profile; startup blocked.");
  else if(!hilProfileReady())USBSerial.println("[HIL] configured aircraft ID required; no implicit A. Explicit startup-only RAM command: HIL NODE <id>.");
  initializeHilIdentityDisplay();displayHilIdentity(false,parameterRebootRequired());
  boot();
}
FLASHMEM void hilLoop(){
  const bool configuring = !session || !session->active();
  setHilParameterConfigurationAllowed(configuring);
  pollUsb();
  if(!booted){if(!hilObservationBusy())pollHilParameterService();hilServiceObservation(nullptr,true);
    static bool lastReboot=false;if(lastReboot!=parameterRebootRequired()){lastReboot=parameterRebootRequired();displayHilIdentity(false,lastReboot);}return;}

  for(unsigned i=0;i<4;++i){Hil::Frame request,reply;auto net=hilNetPoll(request);
    if(wasLink&&!net.linkUp&&session->active()){session->disconnect();USBSerial.println("[HIL] transport lost: session retired; fresh group session required.");}
    wasLink=net.linkUp;
    const uint32_t oldSession=session->sessionId(),oldStep=session->nextStep();
    if(net.frameReady){
      const bool wasActive=session->active();
      const bool replyReady=session->receive(request,millis(),reply);
      if(!wasActive&&session->currentStage()==Hil::Stage::NeedQuiet){
        displayHilIdentity(true,false);shownRunning=true; // HELLO已接受、控制步尚未开始；之后不刷新OLED。
      }
      if(replyReady)hilNetSend(reply);
    }
    // 只捕获首次有效本板COMMIT；重复请求走缓存，不重复记录或推进控制。
    if(session->sessionId()==oldSession&&session->nextStep()==oldStep+1)
      hilObserveCommittedStep(oldSession,oldStep);
    if(session->poll(millis(),reply))hilNetSend(reply);
    if(!net.frameReady)break;
  }
  const auto stage=session->currentStage();
  const bool nowConfig=!session->active();
  setHilParameterConfigurationAllowed(nowConfig);
  if(nowConfig&&(shownRunning||shownReboot!=parameterRebootRequired()))
    displayHilIdentity(false,parameterRebootRequired());
  shownRunning=!nowConfig;shownReboot=parameterRebootRequired();
  if(!hilObservationBusy())pollHilParameterService();
  hilServiceObservation(session,stage==Hil::Stage::Ready||stage==Hil::Stage::Idle||stage==Hil::Stage::Failed);
}
#endif
