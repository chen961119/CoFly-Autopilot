// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：唯一模型状态发布边界：本机 att=deg→rad、机体系 ang_vel=deg/s→rad/s；同时发布空速值/有效性/逻辑采样时间，再调用共用速度滤波和角加速度差分。只给 A 发布八通道遥控；绝不替 PC 填 B/C 目标或上级贡献。四元数为 WXYZ，反演原公开姿态 roll/yaw 符号。
// CoFly HIL NEW | 2026-10-21 v1.0
// CoFly HIL N11 | Local SI publication only; remote states/commands still arrive on UART.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_adapter.h"
#include "hil/hil_clock.h"
#include "hil/hil_output.h"
#include "sensors/sensor_processing.h"
#include "sensors/filters.h"
#include "config/aircraft_config.h"
#include "radio_comm/radio_comm.h"
#include "math/units.h"
#include <math.h>
bool hilApplyLocalState(const Hil::State&s,uint32_t step,bool first){
  Hil::setStepTime(step);
  for(unsigned i=0;i<3;++i){att[i]=Units::toRadians(s.attitudeDeg[i]);ang_vel[i]=Units::toRadians(s.rateDeg[i]);acc[i]=0.0f;}
  // [CoFly HIL 2026-10-27 v1.0] 发布新基线空速闭环依赖的有效性和逻辑采样时间。
  publishHilAirspeed(s.airspeed);
  // filters.cpp L186-191 publishes NEGATED quaternion roll/yaw and positive pitch.
  // Invert those exact signs here so quat and the injected public CoFly attitude agree.
  const float cr=cosf(-att[0]*0.5f),sr=sinf(-att[0]*0.5f),cp=cosf(att[1]*0.5f),sp=sinf(att[1]*0.5f),
              cy=cosf(-att[2]*0.5f),sy=sinf(-att[2]*0.5f);
  quat[0]=cr*cp*cy+sr*sp*sy;quat[1]=sr*cp*cy-cr*sp*sy;
  quat[2]=cr*sp*cy+sr*cp*sy;quat[3]=cr*cp*sy-sr*sp*cy;
  if(aircraftId()==1){float*channels[]={&radio_channel1_normalized,&radio_channel2_normalized,&radio_channel3_normalized,
    &radio_channel4_normalized,&radio_channel5_normalized,&radio_channel6_normalized,&radio_channel7_normalized,&radio_channel8_normalized};
    for(unsigned i=0;i<8;++i)*channels[i]=s.radio[i];}
  hilSetVirtualOutputPermit((s.flags&Hil::StateOutputPermit)!=0);
  updateAngularVelocityFilters();
  updateAngularAccelerationWithDt(first?0.0f:float(HilConfig::StepUs)*1.0e-6f);
  for(unsigned i=0;i<3;++i)if(!Hil::finite(ang_vel_filtered[i])||!Hil::finite(ang_acc[i]))return false;
  return true;
}
#endif
