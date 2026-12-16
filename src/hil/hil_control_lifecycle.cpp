// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：新会话复位边界：重建新版本 ControllerInstances（含空速 PI/INDI/偏航历史）、输出、目标、模式、手动输入、滤波器、差分历史、本机/远端状态。链路对象/解析器由 serial_phase 复位。保留参数，作动器不写出；PREPARE 在 RUN 前重新发布传感器。
// CoFly HIL NEW | 2026-10-21 v1.0
// CoFly HIL N12 | New-session reset only. No original controller implementation is changed.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_control_lifecycle.h"
#include "hil/hil_clock.h"
#include "hil/hil_output.h"
#include "control/controller_instances.h"
#include "control/control_output.h"
#include "control/command_generation.h"
#include "control/control_modes.h"
#include "control/control_pipeline.h"
#include "sensors/sensor_processing.h"
#include "sensors/filters.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "actuators/actuator_output.h"
// [CoFly HIL 2026-10-27 v1.0] 对照新控制实例/滤波状态；旧手动控制器已移除，不能恢复。
void hilResetSharedControl(){
  controlControllers()=ControllerInstances{};
  rollControlOutput={};pitchPidControlOutput={};pitchIndiControlOutput={};
  rollDampingControlOutput={};yawRateControlOutput={};throttleControlOutput={};configurationControlOutput={};
  targets={};commands={};for(auto&t:slaveTargets)t={};for(auto&c:slaveCommands)c={};
  slaveCommand=SlaveCommand{MANUAL_MODE,{}, {0,0,0,0,0}};
  initializeInitialControlMode();initializeControlFilters();resetAngularAccelerationState();
  gyroFiltXIndi.reset(0);gyroFiltYIndi.reset(0);gyroFiltZIndi.reset(0);
  float*remote[]={att_B,att_C,att_D,att_E,att_F,att_G,ang_vel_B,ang_vel_C,ang_vel_D,ang_vel_E,ang_vel_F,ang_vel_G};
  for(auto*p:remote)for(unsigned i=0;i<3;++i)p[i]=0;
  for(unsigned i=0;i<3;++i){att[i]=0;ang_vel[i]=0;ang_vel_filtered[i]=0;ang_acc[i]=0;acc[i]=0;}
  quat[0]=1;quat[1]=quat[2]=quat[3]=0;
  // 负值只用于复位到无有效反馈；PREPARE 会在 RUN 前发布有效模型样本。
  publishHilAirspeed(-1.0f);airspeed=0;
  for(float&v:ActuatorOutput)v=0;
  hilSetVirtualOutputPermit(false);Hil::setStepTime(0);
}
#endif
