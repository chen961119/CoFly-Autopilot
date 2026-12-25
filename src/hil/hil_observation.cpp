// [HIL CFG 2026-10-28 v2.0] 配置阶段显式参数读写/EEPROM机号保存；会话期冻结配置和OLED。Firmware=0x26102802；2ms/10ms与控制核心不变。
// [HIL OBS 2026-10-28 v1.0] 锁步观察：USB只读地面站+每板SD50Hz逻辑采样。
// 普通固件排除此文件；配置参数桥独立管理读写，真实传感器、Servo输出及OLED周期刷新禁用。
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_observation.h"
#include "logging/flight_storage.h"
#include "hil/hil_clock.h"
#include "hil/hil_output.h"
#include "hil/hil_profile.h"
#include "config/aircraft_config.h"
#include "parameters/parameter_service.h"
#include "config/serial_config.h"
#include "ground_station_service/ground_station_service.h"
#include <Arduino.h>
#include <SD.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#ifndef DMAMEM
#define DMAMEM
#endif
#ifndef FLASHMEM
#define FLASHMEM
#endif
namespace {
// 公共 CSV 表头包含完整字段名，比数值行长。只给表头预留额外空间。
constexpr size_t HeaderBytes=6144, RowBytes=4096, QueueDepth=4;
constexpr uint32_t LogEverySteps=20000/HilConfig::StepUs;
static_assert(20000%HilConfig::StepUs==0,"50Hz logical SD logging requires integral steps");
// Teensy4.1：纯观察缓冲放RAM2，不挤占控制计算的RAM1/ITCM；使用前均由formatter写入。
DMAMEM char rows[QueueDepth][RowBytes];size_t lengths[QueueDepth]{};
unsigned head=0,tail=0,queued=0,nodeId=0;
uint32_t lastSession=0,lastStep=Hil::NoStep,recorded=0,dropped=0,errors=0,maxSdUs=0,lastFlush=0;
bool sdReady=false,hasCommit=false;File logFile;
char command[96]{};DMAMEM char reply[2048];size_t txOffset=0,txLength=0;
uint32_t usbDropped=0,lastGroundMs=0;
bool groundPending=false,replyOverflow=false;
void measureSd(uint32_t start){const uint32_t elapsed=uint32_t(micros()-start);if(elapsed>maxSdUs)maxSdUs=elapsed;}
bool writeBytes(const char*p,size_t n){
  const uint32_t start=micros();const size_t done=logFile.write(reinterpret_cast<const uint8_t*>(p),n);measureSd(start);
  if(done!=n){++errors;sdReady=false;return false;}return true;
}
// 仅改/增指定key；复用原地面站DATA/CONFIG的单位和机间缓存来源。
FLASHMEM __attribute__((noinline)) bool setField(const char*key,const char*value){
  const size_t keylen=strlen(key);static DMAMEM char rebuilt[sizeof(reply)];size_t used=0;
  char *save=nullptr;bool found=false;
  for(char*p=strtok_r(reply,"\t\r\n",&save);p;p=strtok_r(nullptr,"\t\r\n",&save)){
    const bool match=!strncmp(p,key,keylen)&&p[keylen]=='=';
    const int n=snprintf(rebuilt+used,sizeof(rebuilt)-used,"%s%s%s%s",used?"\t":"",match?key:p,match?"=":"",match?value:"");
    if(n<0||size_t(n)>=sizeof(rebuilt)-used)return false;used+=size_t(n);found=found||match;
  }
  if(!found){const int n=snprintf(rebuilt+used,sizeof(rebuilt)-used,"\t%s=%s",key,value);
    if(n<0||size_t(n)>=sizeof(rebuilt)-used)return false;used+=size_t(n);}
  if(used+2>sizeof(rebuilt))return false;rebuilt[used++]='\n';rebuilt[used]=0;memcpy(reply,rebuilt,used+1);return true;
}
void numberField(const char*key,uint64_t value){if(replyOverflow)return;char text[32];snprintf(text,sizeof(text),"%llu",static_cast<unsigned long long>(value));if(!setField(key,text))replyOverflow=true;}
FLASHMEM __attribute__((noinline)) void formatGroundReply(const Hil::Session*s){
  replyOverflow=false;
  // 有界token解析，避免scanf把与只读遥测无关的大型格式扫描运行库拉进ITCM。
  char input[sizeof(command)];memcpy(input,command,sizeof(input));char*words[4]{};unsigned count=0;char*save=nullptr;
  for(char*p=strtok_r(input," \t",&save);p&&count<4;p=strtok_r(nullptr," \t",&save))words[count++]=p;
  const char*verb=count>=2?words[1]:"";const char*idtext=count>=3?words[2]:"";uint32_t id=0;
  bool valid=count==3&&!strcmp(words[0],"GCS")&&*idtext;
  uint64_t numeric=0;for(const char*p=idtext;*p;++p){if(*p<'0'||*p>'9'){valid=false;break;}numeric=numeric*10+unsigned(*p-'0');if(numeric>UINT32_MAX){valid=false;break;}}
  id=valid?uint32_t(numeric):0;
  const bool allowed=valid&&(!strcmp(verb,"CAPS")||!strcmp(verb,"DATA")||!strcmp(verb,"CONFIG"));
  if(!allowed){snprintf(reply,sizeof(reply),"@COFLY\t%lu\tERROR\tHIL_READ_ONLY\tOnly GCS CAPS/DATA/CONFIG are allowed\n",static_cast<unsigned long>(id));return;}
  if(!strcmp(verb,"CAPS")){
    snprintf(reply,sizeof(reply),"@COFLY\t%lu\tCAPS\tversion=1\timu=HIL_STATE\tairspeed=HIL_STATE\trotate=DISABLED\tbarometer=DISABLED\tradio=HIL_NORMALIZED\tcalibration=DISABLED\tsensor_setting=DISABLED\tflight_modes=REMOVED\treboot=DISABLED\tradio_calibration=DISABLED\thil=1\tparameter_config=SUPPORTED\toled=STATE_ONLY\n",static_cast<unsigned long>(id));
  }else{
    // 白名单在调用共享formatter前生效；不能直接开放其RC_SAVE/REBOOT分支。
    char copy[sizeof(command)];memcpy(copy,command,sizeof(copy));handleGroundStationCommand(copy,reply,sizeof(reply));
  }
  const bool current=hasCommit&&s&&s->healthy()&&s->sessionId()==lastSession&&s->nextStep()==lastStep+1&&s->currentStage()==Hil::Stage::Ready;
  numberField("read_only",!hilParameterConfigurationAllowed());
  numberField("hil_configurable",hilParameterConfigurationAllowed());
  numberField("hil_config_ready",hilParameterStartReady());
  numberField("hil_reboot_required",parameterRebootRequired());
  numberField("hil_node",aircraftId());numberField("hil_count",aircraftCount());
  numberField("hil_stage",s?unsigned(s->currentStage()):0);
  numberField("hil_ready",hilProfileReady());
  numberField("hil",1);numberField("hil_valid",current);numberField("hil_session",s?s->sessionId():0);
  numberField("hil_step",current?lastStep:Hil::NoStep);numberField("hil_sim_us",current?uint64_t(lastStep)*HilConfig::StepUs:0);
  numberField("hil_wall_ms",millis());numberField("hil_virtual_permit",!hilVirtualOutputLocked());
  numberField("hil_physical_output_enabled",0);numberField("hil_sd_ready",sdReady);
  numberField("hil_sd_rows",recorded);numberField("hil_sd_dropped",dropped);numberField("hil_sd_errors",errors);
  numberField("hil_sd_max_us",maxSdUs);numberField("hil_usb_dropped",usbDropped);
  numberField("hil_acc_valid",0);numberField("hil_raw_rc_valid",0);
  numberField("hil_normalized_rc_valid",nodeId==1);
  if(!strcmp(verb,"DATA"))numberField("ms",hasCommit?uint32_t(uint64_t(lastStep)*HilConfig::StepUs/1000):0);
  if(!strcmp(verb,"CONFIG")&&!current){for(char c='a';c<='c';++c){char key[]={'v','_',c,0};numberField(key,0);}}
  if(replyOverflow||!*reply)snprintf(reply,sizeof(reply),"@COFLY\t%lu\tERROR\tDATA_TOO_LONG\tHIL snapshot exceeds capacity\n",static_cast<unsigned long>(id));
}
}
FLASHMEM __attribute__((noinline)) void openHilLog(unsigned node){
  nodeId=node;sdReady=SD.begin(BUILTIN_SDCARD);if(!sdReady){++errors;return;}
  char name[20];bool found=false;
  // 使用HIL独立命名空间，绝不打开/追加既有实飞datalog文件；编号耗尽则显式失败。
  for(unsigned i=1;i<1000;++i){snprintf(name,sizeof(name),"HIL%u_%03u.CSV",node,i);if(!SD.exists(name)){found=true;break;}}
  if(!found){sdReady=false;++errors;return;}
  logFile=SD.open(name,FILE_WRITE);if(!logFile){sdReady=false;++errors;return;}
  static DMAMEM char header[HeaderBytes];size_t n=formatHilFlightLog(true,header,sizeof(header));
  if(!n){sdReady=false;++errors;return;}
  const char*columns=",hil_node,hil_session,hil_step,hil_sim_us,hil_wall_us,hil_local_commit,hil_virtual_permit,hil_physical_output_enabled,hil_acc_valid,hil_strain_valid,hil_airdata_valid,hil_rotate_valid,hil_raw_rc_valid,hil_normalized_rc_valid\n";
  if(!writeBytes(header,n)||!writeBytes(columns,strlen(columns)))return;
  const uint32_t start=micros();logFile.flush();measureSd(start);lastFlush=millis();
}
void hilBeginObservation(unsigned node) {
  runStorageOperation([](void *arg) {
    openHilLog(*static_cast<unsigned *>(arg));
    return true;
  }, &node);
}
FLASHMEM __attribute__((noinline)) void hilObserveCommittedStep(uint32_t session,uint32_t step){
  if(hasCommit&&session==lastSession&&step==lastStep)return;
  lastSession=session;lastStep=step;hasCommit=true;
  if(step%LogEverySteps||!sdReady)return;
  if(queued==QueueDepth){++dropped;return;}
  char*row=rows[tail];size_t n=formatHilFlightLog(false,row,RowBytes);
  if(!n){++errors;return;}
  const int extra=snprintf(row+n,RowBytes-n,",%u,%lu,%lu,%llu,%lu,1,%u,0,0,0,0,0,0,%u\n",nodeId,
    static_cast<unsigned long>(session),static_cast<unsigned long>(step),
    static_cast<unsigned long long>(uint64_t(step)*HilConfig::StepUs),static_cast<unsigned long>(micros()),unsigned(!hilVirtualOutputLocked()),unsigned(nodeId==1));
  if(extra<0||size_t(extra)>=RowBytes-n){++errors;return;}
  lengths[tail]=n+size_t(extra);tail=(tail+1)%QueueDepth;++queued;
}
FLASHMEM __attribute__((noinline)) bool hilQueueGroundRequest(const char*line){
  if(strncmp(line,"GCS",3))return false;
  if(groundPending||txLength){++usbDropped;return true;}
  if(strlen(line)>=sizeof(command)){++usbDropped;return true;}
  strcpy(command,line);groundPending=true;return true;
}
FLASHMEM __attribute__((noinline)) void hilServiceObservation(const Hil::Session*s,bool safeWindow){
  if(hilParameterServiceBusy())return; // 参数协议整行/列表优先，避免USB字节交错。
  if(txOffset<txLength){
    const int available=USBSerial.availableForWrite();if(available>0){size_t n=txLength-txOffset;if(n>128)n=128;if(n>size_t(available))n=size_t(available);
      txOffset+=USBSerial.write(reinterpret_cast<const uint8_t*>(reply+txOffset),n);}
    if(txOffset==txLength)txOffset=txLength=0;
  }
  if(!safeWindow)return;
  // DATA后接CONFIG，因此总请求限10Hz；图形仍按地面站5Hz刷新。
  if(groundPending&&!txLength&&uint32_t(millis()-lastGroundMs)>=100){
    formatGroundReply(s);txOffset=0;txLength=strlen(reply);groundPending=false;lastGroundMs=millis();
  }
  // Keep the existing lockstep safe windows. The owner completes all card
  // access before the session can resume or reuse the row buffer.
  if (sdReady && (queued || uint32_t(millis() - lastFlush) >= 2000)) {
    runStorageOperation([](void *) {
      if (queued) {
        if (writeBytes(rows[head], lengths[head])) ++recorded;
        head = (head + 1) % QueueDepth;
        --queued;
      }
      if (sdReady && uint32_t(millis() - lastFlush) >= 2000) {
        const uint32_t start = micros();
        logFile.flush();
        measureSd(start);
        lastFlush = millis();
      }
      return true;
    }, nullptr);
  }
}
#endif

#if COFLY_BUILD_HIL
bool hilObservationBusy(){return groundPending||txLength;}
#endif
