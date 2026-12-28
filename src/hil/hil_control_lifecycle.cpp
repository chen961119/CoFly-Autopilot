// 新会话使用实飞控制初始化入口，另行复位仿真输入、时钟和输出许可。
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_control_lifecycle.h"
#include "hil/hil_clock.h"
#include "hil/hil_output.h"
#include "radio/radio_comm.h"
#include "control/control_pipeline.h"
#include "sensors/sensor_processing.h"
#include "imu/filters.h"
#include "links/interaircraft_comm.h"
#include "mixer/actuators/actuator_output.h"
void hilResetSharedControl(){
  resetInjectedRadio();
  resetControlPipeline();
  initializeControlFilters();
  float*remote[]={att_B,att_C,att_D,att_E,att_F,att_G,ang_vel_B,ang_vel_C,ang_vel_D,ang_vel_E,ang_vel_F,ang_vel_G};
  for(auto*p:remote)for(unsigned i=0;i<3;++i)p[i]=0;
  for(unsigned i=0;i<3;++i){att[i]=0;ang_vel[i]=0;ang_vel_filtered[i]=0;ang_acc[i]=0;acc[i]=0;}
  quat[0]=1;quat[1]=quat[2]=quat[3]=0;
  airspeed=0;
  for(float&v:ActuatorOutput)v=0;
  hilSetVirtualOutputPermit(false);Hil::setStepTime(0);
}
#endif
