#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_virtual_params.h"
#include "config/aircraft_config.h"
#include "parameters/actuator_parameter_validation.h"
#include "parameters/parameter_text.h"
#include "storage/parameter_sd.h"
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
bool applied=false, ramOnly=false;
int32_t originalSave=0;

bool bindingField(const FlightParameter &p) {
  return p.readOnly && p.storage == ParameterStorage::SD && !strcmp(p.group, "RC tuning");
}

// These independent settings used to be constants. Missing entries use the
// compiled defaults, never the previous session's last live tuning values.
bool formerlyFixed(const char *name) {
  static constexpr const char *keys[] = {
      "indi_pitch_eff_ref_mps", "ibs_roll_segment_length_m",
      "roll_pid_rate_limit_dps", "pitch_pid_rate_limit_dps",
      "indi_pitch_angle_gain", "indi_pitch_ff_limit_dps", "indi_pitch_q_limit_dps",
      "ibs_roll_k1", "ibs_roll_k2", "ibs_roll_angle_jerk", "ibs_roll_angle_h_s",
      "ibs_roll_rate_jerk", "ibs_roll_rate_h_s"};
  for (const auto *key : keys) if (!strcmp(name, key)) return true;
  return false;
}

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
  bool hasIbsModel=false;
  size_t offset=view.records;
  for(size_t row=0;row<view.rows;++row){
    char record[PARAMETER_RECORD_BUFFER_SIZE], *name, *type;
    double v;
    const uint16_t error=uint16_t(1000+row+1);
    if(!ParameterText::line(file,total,offset,record,sizeof(record))||
       !ParameterText::decode(record,name,type,v))return error;
    // 旧表的两项 PWM 斜率已停用，行程只读上下偏角。
    if(!strcmp(type,"float") && (!strcmp(name,"indi_pitch_pwm_to_rad_k") ||
                                !strcmp(name,"ibs_roll_pwm_to_rad_k")))continue;
    const char *key=ParameterText::migrateControlKey(name,v,view.aircraftId);
    if(!key){
      if(strcmp(type,"float"))return error;
      continue;
    }
    const size_t i=findParameterIndex(table,count,key);
    if(i==count && legacyIntegral.consume(name,type,v))continue;
    if(i==count||present[i])return error;
    const auto &p=table[i];
    if(p.storage!=ParameterStorage::SD||p.effect!=ParameterEffect::Immediate||(p.readOnly&&!bindingField(p))||
       strcmp(p.type(),type)||!validParameterValue(p,v))return error;
#if !defined(COFLY_BUILD_SIL)
    // 与 hilLoadReadOnlyProfile 一致，HIL 始终关闭这两个机间链路调试输出。
    if(!strcmp(name,"usb_commandlink_debug")||!strcmp(name,"usb_sensorlink_debug"))v=0;
#endif
    if(!strcmp(p.group,"IBS") && strcmp(p.name,"ibs_roll_increment_gain") && !formerlyFixed(p.name))hasIbsModel=true;
    values[i]=v;
    present[i]=true;
  }
  for(size_t i=0;i<count;++i){
    const auto &p=table[i];
    // Earlier PC profiles omit the firmware-managed CH5..8 bindings (all off).
    if(!present[i] && bindingField(p)){
      values[i]=p.defaultValue;
      present[i]=true;
    }
    if(p.storage!=ParameterStorage::SD||p.readOnly||p.effect!=ParameterEffect::Immediate||present[i])continue;
    if(formerlyFixed(p.name))values[i]=p.defaultValue;
    // 原有 IBS 标定仅兼容整组缺失的旧文件。
    else if(!hasIbsModel && !strcmp(p.group,"IBS") && strcmp(p.name,"ibs_roll_increment_gain"))
      values[i]=p.defaultValue;
    else return 5;
    present[i]=true;
  }
  legacyIntegral.apply(table,count,values);
  if(!validActuatorPwmParameters(table,count,values,indices.actuators))return 6;
  const size_t lo=findParameterIndex(table,count,"airspeed_min"),hi=findParameterIndex(table,count,"airspeed_max");
  if(lo==count||hi==count||values[lo]>=values[hi])return 7;
  // 所有校验通过后才覆盖本机 RAM，保留 USB 修改过的真实值和启动覆盖值。
  for(size_t i=0;i<count;++i)if(present[i])before[i]=table[i].read();
  for(size_t i=0;i<count;++i)if(present[i])table[i].write(values[i]);
  originalSave=ParameterSD::saveEnabled;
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
bool editableInSession(const FlightParameter &p){
  if(p.readOnly || p.effect!=ParameterEffect::Immediate)return false;
  if(p.integer==&ParameterSD::saveEnabled)return applied;
#if defined(COFLY_BUILD_SIL)
  return p.storage==ParameterStorage::SD;
#else
  return p.storage==ParameterStorage::SD &&
    strcmp(p.name,"usb_commandlink_debug") && strcmp(p.name,"usb_sensorlink_debug");
#endif
}
// Without a PC file, take a reversible copy before the first USB write.
void beginRamTuning(){
  if(applied || ramOnly)return;
  size_t count=0;
  const auto *table=flightParameterTable(count);
  if(!table || count>PARAMETER_COUNT_LIMIT)return;
  for(size_t i=0;i<count;++i){
    present[i]=editableInSession(table[i]);
    values[i]=before[i]=table[i].read();
  }
  originalSave=ParameterSD::saveEnabled;
  ramOnly=true;
}
// 参数表仅覆盖本会话的 RAM。before 在首次导入时保存，直到停止才还原。
static uint16_t applyValue(const FlightParameter *table,size_t count,size_t i,double value){
  if(table[i].integer==&ParameterSD::saveEnabled){
    if(!validParameterValue(table[i],value))return 4;
    // 模拟 EEPROM 开关，本次会话结束恢复实板设置。
    table[i].writeRuntime(value);
    return 0;
  }
  if(!present[i])return 3;
  if(!validParameterValue(table[i],value))return 4;
  ParameterIndices indices{};
  if(!indices.initialize(table,count))return 5;
  const size_t lo=findParameterIndex(table,count,"airspeed_min");
  const size_t hi=findParameterIndex(table,count,"airspeed_max");
  const double old=values[i];
  values[i]=value;
  if(!validActuatorPwmParameters(table,count,values,indices.actuators) ||
     lo==count || hi==count || values[lo]>=values[hi]){
    values[i]=old;
    return 6;
  }
  table[i].writeRuntime(value);
  return 0;
}

#if defined(COFLY_BUILD_SIL) && COFLY_AIRCRAFT_COUNT == 3
// The receiving aircraft validates its own coupled limits. Never enqueue this write.
bool applySilPeerValue(size_t i,double value){
  size_t count=0;
  const auto *table=flightParameterTable(count);
  return applied && i<count && table[i].storage==ParameterStorage::SD && !applyValue(table,count,i,value);
}
#endif

uint16_t tuneParameter(const Decoded& d){
  if((!applied && !ramOnly) || d.length!=64 || d.payload[63])return 1;
  char record[64], *name, *type;
  memcpy(record,d.payload,sizeof(record));
#if defined(COFLY_BUILD_SIL) && COFLY_AIRCRAFT_COUNT == 3
  if(!strncmp(record,"@sync",5))return silSelect(record+5);
#endif
  double value;
  if(!ParameterText::decode(record,name,type,value))return 2;
  size_t count=0;
  const auto *table=flightParameterTable(count);
  const size_t i=findParameterIndex(table,count,name);
  if(i==count || !editableInSession(table[i]) || strcmp(type,table[i].type()))return 3;
#if defined(COFLY_BUILD_SIL) && COFLY_AIRCRAFT_COUNT == 3
  const double previous=table[i].read();
  const uint16_t status=applyValue(table,count,i,value);
  if(!status)silFinishTune(table[i],previous!=table[i].read());
  return status;
#else
  return applyValue(table,count,i,value);
#endif
}
bool parametersPending(){return received&&!applied;}
bool parametersActive(){return applied;}
void restoreParameters(){
  if(applied || ramOnly){
    ParameterSD::saveEnabled=originalSave;
    size_t count=0;
    const auto *table=flightParameterTable(count);
    for(size_t i=0;i<count;++i)if(present[i])table[i].write(before[i]);
  }
  received=total=0;
  applied=ramOnly=false;
}
}
#endif
