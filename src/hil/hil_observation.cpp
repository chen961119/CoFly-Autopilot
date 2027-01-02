// USB telemetry and SD logs use committed HIL samples, independent of each other.
// 普通固件排除此文件；配置参数桥独立管理读写，真实传感器、Servo输出及OLED周期刷新禁用。
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_observation.h"
#include "tasks/storage_queue.h"
#include "system/decimal64.h"
#include "hil/hil_clock.h"
#include "hil/hil_output.h"
#include "hil/hil_profile.h"
#include "config/aircraft_config.h"
#include "parameters/parameter_service.h"
#include "parameters/parameter_record.h"
#include "links/interaircraft_comm.h"
#include "config/serial_config.h"
#include "telemetry/ground_station_service.h"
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
uint32_t usbDropped=0,usbStalls=0,slowSince=uint32_t(-5000);
bool groundPending=false;
void measureSd(uint32_t start){const uint32_t elapsed=uint32_t(micros()-start);if(elapsed>maxSdUs)maxSdUs=elapsed;}
bool writeBytes(const char*p,size_t n){
  const uint32_t start=micros();const size_t done=logFile.write(reinterpret_cast<const uint8_t*>(p),n);measureSd(start);
  if(done!=n){++errors;sdReady=false;return false;}return true;
}
// Periodic frames and explicit queries share the live USB formatter. Nothing
// below reads the physical sensors or writes a configuration during simulation.
bool validCommit(const Hil::Session *s) {
  return hasCommit && s && s->healthy() && s->sessionId()==lastSession &&
         s->nextStep()==lastStep+1 && s->currentStage()==Hil::Stage::Ready;
}

void frameError(uint32_t id) {
  snprintf(reply,sizeof(reply),"@COFLY\t%lu\tERROR\tDATA_TOO_LONG\tHIL frame overflow\n",
           static_cast<unsigned long>(id));
}

FLASHMEM void groundFrame(const Hil::Session *s,const char *verb,uint32_t id) {
  const unsigned long request=id;
  const bool current=validCommit(s);
  const unsigned long session=s?s->sessionId():0;
  // Logger and the USB formatter read the same 50 Hz snapshot.
  const uint32_t sampleStep=lastStep-lastStep%LogEverySteps;
  if(!strcmp(verb,"CAPS")) {
    snprintf(reply,sizeof(reply),
      "@COFLY\t%lu\tCAPS\tversion=1\timu=HIL_STATE\timu_sampled=1\tairspeed=HIL_STATE"
      "\trotate=DISABLED\tradio=HIL_RECEIVER_US\tcalibration=DISABLED\tsensor_setting=DISABLED"
      "\tflight_modes=MANUAL,STABILIZE\treboot=DISABLED\tradio_calibration=DISABLED"
      "\tparameter_config=SUPPORTED\toled=STATE_ONLY\tvirtual=1\tstream=1\thil_usb=1\tgit_commit=%s\n",request,COFLY_GIT_COMMIT);
  } else if(!strcmp(verb,"DATA")) {
    formatGroundData(id,reply,sizeof(reply));
  } else if(!strcmp(verb,"CONFIG")) {
    formatGroundConfiguration(id,reply,sizeof(reply));
    if(!current) {
      for(char *p=reply;(p=strstr(p,"\tv_"));p+=3)
        if(p[4]=='=')p[5]='0';
    }
  } else if(!strcmp(verb,"TIMES")) {
    const auto links=lastLinkReceiveTimes();
    const unsigned long now=Hil::communicationMs();
    snprintf(reply,sizeof(reply),
      "@COFLY\t%lu\tTIMES\tms=%lu\tairspeed_ms=%lu\trotate_ms=0"
      "\tleft_ms=%lu\tright_ms=%lu\tparent_ms=%lu\n",request,now,current?now:0ul,
      (unsigned long)links.leftMs,(unsigned long)links.rightMs,(unsigned long)links.parentMs);
  } else {
    snprintf(reply,sizeof(reply),"@COFLY\t%lu\tERROR\tUNSUPPORTED\tUnsupported HIL command\n",request);
    return;
  }
  const size_t n=strlen(reply);
  if(!n || reply[n-1]!='\n'){frameError(id);return;}
  DecimalBuffer simTime;
  const size_t room=sizeof(reply)-n+1;
  int written=snprintf(reply+n-1,room,
    "\thil=1\thil_node=%d\thil_count=%d\thil_ready=%d\thil_stage=%u\thil_session=%lu"
    "\thil_valid=%d\thil_step=%lu\thil_sim_us=%s\thil_wall_ms=%lu"
    "\thil_configurable=%d\thil_config_ready=%d\thil_reboot_required=%d\tread_only=%d\thil_tuning=%d"
    "\thil_virtual_permit=%d\thil_physical_output_enabled=0\thil_acc_valid=0"
    "\thil_raw_rc_valid=%d\thil_normalized_rc_valid=%d\thil_sd_ready=%d"
    "\thil_sd_rows=%lu\thil_sd_dropped=%lu\thil_sd_errors=%lu\thil_sd_max_us=%lu\thil_usb_dropped=%lu\n",
    aircraftId(),aircraftCount(),hilProfileReady(),s?unsigned(s->currentStage()):0,session,
    current,(unsigned long)(current?sampleStep:Hil::NoStep),
    decimal64(current?uint64_t(sampleStep)*HilConfig::StepUs:0,simTime),(unsigned long)millis(),
    hilParameterConfigurationAllowed(),hilParameterStartReady(),parameterRebootRequired(),
    !hilParameterConfigurationAllowed()&&!hilUsbTuningAvailable(),hilUsbTuningAvailable(),
    current&&!hilVirtualOutputLocked(),current&&nodeId==1,current&&nodeId==1,sdReady,
    (unsigned long)recorded,(unsigned long)dropped,(unsigned long)errors,(unsigned long)maxSdUs,
    (unsigned long)usbDropped);
  if(written<0 || size_t(written)>=room)frameError(id);
}

FLASHMEM void formatGroundReply(const Hil::Session *s) {
  char *words[5]{},*save=nullptr;
  unsigned count=0;
  for(char *p=strtok_r(command," \t",&save);p&&count<5;p=strtok_r(nullptr," \t",&save))
    words[count++]=p;
  uint32_t id=0;
  if(count<3 || strcmp(words[0],"GCS") || !ParameterRecord::parseUnsigned(words[2],id)){
    strcpy(reply,"@COFLY\t0\tERROR\tSYNTAX\tInvalid GCS request\n");
  } else if(count==4 && !strcmp(words[1],"PING") && (!strcmp(words[3],"0")||!strcmp(words[3],"1"))){
    if(words[3][0]=='1')slowSince=millis();
    snprintf(reply,sizeof(reply),"@COFLY\t%lu\tPING\tms=%lu\n",(unsigned long)id,(unsigned long)millis());
  } else if(count==3) {
    groundFrame(s,words[1],id);
  } else {
    snprintf(reply,sizeof(reply),"@COFLY\t%lu\tERROR\tUNSUPPORTED\tUnsupported HIL request\n",(unsigned long)id);
  }
}

struct Period {
  uint32_t last=0;
  bool due(uint32_t now,uint32_t period) {
    if(uint32_t(now-last)<period)return false;
    last=now;
    return true;
  }
};

FLASHMEM bool nextStreamFrame(const Hil::Session *s) {
  static Period heartbeat,data,config,quality;
  static uint32_t seq=0;
  const uint32_t now=millis();
  const bool slow=uint32_t(now-slowSince)<5000;
  if(heartbeat.due(now,1000)) {
    const bool current = validCommit(s);
    static bool previous = current;
    static uint32_t calRevision = 0;
    if (current != previous) ++calRevision;
    previous = current;
    snprintf(reply,sizeof(reply),
      "@COFLY\t0\tHEARTBEAT\tms=%lu\thil_session=%lu\thil_tuning=%d\thil_valid=%d\tparam_rev=%lu\tcal_rev=%lu\n",
      (unsigned long)now,(unsigned long)(s?s->sessionId():0),hilUsbTuningAvailable(),current,
      (unsigned long)FlightParameter::revision.load(std::memory_order_relaxed),(unsigned long)calRevision);
  } else if(validCommit(s) && data.due(now,200)) {
    groundFrame(s,"DATA",0);
  } else if(quality.due(now,1000)) {
    snprintf(reply,sizeof(reply),
      "@COFLY\t0\tLINK\tms=%lu\tconfig_hz=%d\tstalls=%lu\tskipped=%lu\n",
      (unsigned long)now,slow?1:2,(unsigned long)usbStalls,(unsigned long)usbDropped);
  } else if(config.due(now,slow?1000:500)) {
    groundFrame(s,"CONFIG",0);
  } else return false;
  const size_t n=strlen(reply);
  if(!n || reply[n-1]!='\n' || n+16>=sizeof(reply) || strstr(reply,"\tERROR\t")){
    ++usbDropped;
    return false;
  }
  snprintf(reply+n-1,sizeof(reply)-n+1,"\tseq=%lu\n",(unsigned long)seq++);
  return true;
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
  const char*columns=",hil_node,hil_session,hil_step,hil_sim_us,hil_wall_us,hil_local_commit,hil_virtual_permit,hil_physical_output_enabled,hil_acc_valid,hil_airdata_valid,hil_rotate_valid,hil_raw_rc_valid,hil_normalized_rc_valid\n";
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
  DecimalBuffer timeUs;
  const int extra=snprintf(row+n,RowBytes-n,",%u,%lu,%lu,%s,%lu,1,%u,0,0,0,0,%u,%u\n",nodeId,
    static_cast<unsigned long>(session),static_cast<unsigned long>(step),
    decimal64(uint64_t(step)*HilConfig::StepUs,timeUs),static_cast<unsigned long>(micros()),unsigned(!hilVirtualOutputLocked()),unsigned(nodeId==1),unsigned(nodeId==1));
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
  if(!USBSerial) {
    txLength=txOffset=0;
    groundPending=false;
  }
  if(txOffset<txLength){
    const int available=USBSerial.availableForWrite();if(available>0){size_t n=txLength-txOffset;if(n>128)n=128;if(n>size_t(available))n=size_t(available);
      txOffset+=USBSerial.write(reinterpret_cast<const uint8_t*>(reply+txOffset),n);}
    if(available<=0)++usbStalls;
    if(txOffset==txLength)txOffset=txLength=0;
  }
  if(!safeWindow)return;
  if(USBSerial && !txLength && !hilParameterServiceBusy()) {
    if(groundPending) {
      formatGroundReply(s);
      groundPending=false;
      txLength=strlen(reply);
    } else if(nextStreamFrame(s)) txLength=strlen(reply);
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
