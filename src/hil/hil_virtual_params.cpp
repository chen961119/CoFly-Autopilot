#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_virtual_params.h"
#include "config/aircraft_config.h"
#include "parameters/actuator_parameter_validation.h"
#include "parameters/parameter_text.h"
#ifdef ARDUINO
#include <Arduino.h>
#else
#define DMAMEM
#endif

namespace Hil {
namespace {
// 单会话临时副本。不经过参数服务的持久化快照、延迟保存或 PARAM SET。
DMAMEM uint8_t file[MaxParamBytes];
DMAMEM double before[PARAMETER_COUNT_LIMIT], values[PARAMETER_COUNT_LIMIT];
DMAMEM bool present[PARAMETER_COUNT_LIMIT];
size_t received=0, total=0;
bool applied=false;

uint16_t applyFile(){
  ParameterText::View view{};
  if(!ParameterText::valid(file,total,view)||view.used!=total||view.legacy)return 2;
  if(view.aircraftCount!=unsigned(aircraftCount())||view.aircraftId!=unsigned(aircraftId()))return 3;
  size_t count=0;
  const auto *table=flightParameterTable(count);
  ParameterIndices indices{};
  if(!table||count>PARAMETER_COUNT_LIMIT||!indices.initialize(table,count))return 4;
  memset(present,0,sizeof(present));
  ParameterText::LegacyIntegralMigration legacyIntegral;
  size_t offset=view.records;
  for(size_t row=0;row<view.rows;++row){
    char record[PARAMETER_RECORD_BUFFER_SIZE], *name, *type;
    double v;
    const uint16_t error=uint16_t(1000+row+1);
    if(!ParameterText::line(file,total,offset,record,sizeof(record))||
       !ParameterText::decode(record,name,type,v))return error;
    const size_t i=findParameterIndex(table,count,name);
    if(i==count && legacyIntegral.consume(name,type,v))continue;
    if(i==count||present[i])return error;
    const auto &p=table[i];
    if(p.storage!=ParameterStorage::SD||p.effect!=ParameterEffect::Immediate||p.readOnly||
       strcmp(p.type(),type)||!validParameterValue(p,v))return error;
    // 与 hilLoadReadOnlyProfile 一致，HIL 始终关闭这两个机间链路调试输出。
    if(!strcmp(name,"usb_commandlink_debug")||!strcmp(name,"usb_sensorlink_debug"))v=0;
    values[i]=v;
    present[i]=true;
  }
  for(size_t i=0;i<count;++i){
    const auto &p=table[i];
    if(p.storage==ParameterStorage::SD&&!p.readOnly&&p.effect==ParameterEffect::Immediate&&!present[i])return 5;
  }
  legacyIntegral.apply(table,count,values);
  if(!validActuatorPwmParameters(table,count,values,indices.actuators))return 6;
  const size_t lo=findParameterIndex(table,count,"airspeed_min"),hi=findParameterIndex(table,count,"airspeed_max");
  if(lo==count||hi==count||values[lo]>=values[hi])return 7;
  // 所有校验通过后才覆盖本机 RAM，保留 USB 修改过的真实值和启动覆盖值。
  for(size_t i=0;i<count;++i)if(present[i])before[i]=table[i].read();
  for(size_t i=0;i<count;++i)if(present[i])table[i].write(values[i]);
  applied=true;
  return 0;
}
}

uint16_t receiveParameters(const Decoded& d){
  if(d.length!=MaxPayload)return 1;
  const size_t size=u32(d.payload),offset=d.step;
  if(!size||size>sizeof(file)||(total&&total!=size)||offset>received||
     offset>=size||offset%ParamChunkBytes)return 1;
  const size_t bytes=size-offset<ParamChunkBytes?size-offset:ParamChunkBytes;
  if(offset<received)return memcmp(file+offset,d.payload+4,bytes)?1:0;
  total=size;
  memcpy(file+offset,d.payload+4,bytes);
  received+=bytes;
  return received==total?applyFile():0;
}
bool parametersPending(){return received&&!applied;}
bool parametersActive(){return applied;}
void restoreParameters(){
  if(applied){
    size_t count=0;
    const auto *table=flightParameterTable(count);
    for(size_t i=0;i<count;++i)if(present[i])table[i].write(before[i]);
  }
  received=total=0;
  applied=false;
}
}
#endif
