// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：调用唯一 runControlCycle→新基线 PWM 映射→共享最终锁定/限幅→原命令打包。结果 5 路顺序为副翼1/副翼2/升降/油门/方向，单位整数 us。新基线 trim 已为绝对 us，不再加1500；虚拟许可只决定回传量，不触碰实物 Servo。
// CoFly HIL NEW | 2026-10-21 v1.0
// [CoFly HIL 2026-10-27 v1.0] 新基线 trim 是绝对 PWM 微秒；完整复用新通道映射。
// CoFly HIL N13 | Original control/mixers/finalizer are called; no Servo call is made here.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_output.h"
#include "hil/hil_protocol.h"
#include "control/control_pipeline.h"
#include "actuators/actuator_output.h"
#include "parameters/control_parameters.h"
#include "config/aircraft_config.h"
namespace {bool permit=false;}
void hilSetVirtualOutputPermit(bool p){permit=p;}
bool hilVirtualOutputLocked(){return !permit;}
bool hilPwmContract(uint16_t low[5],uint16_t high[5],uint16_t locked[5]){
  const int32_t lo[]={pwm_servo1_min_us,pwm_servo2_min_us,pwm_servo3_min_us,pwm_servo4_min_us,pwm_servo5_min_us};
  const int32_t hi[]={pwm_servo1_max_us,pwm_servo2_max_us,pwm_servo3_max_us,pwm_servo4_max_us,pwm_servo5_max_us};
  const float trim[]={pwm_channel1_trim,pwm_channel2_trim,pwm_channel3_trim,pwm_channel4_trim,pwm_channel5_trim};
  for(unsigned i=0;i<5;++i){float center=trim[i];
    if(lo[i]<0||hi[i]>65535||lo[i]>hi[i]||!Hil::finite(center)||center<0||center>65535)return false;
    low[i]=uint16_t(lo[i]);high[i]=uint16_t(hi[i]);locked[i]=uint16_t(static_cast<int>(center));}return true;
}
bool hilRunSharedControl(uint16_t pwm[5]){
  runControlCycle();
  const ActuatorCommand&c=commands.local;const float logic[]={c.aileron1,c.aileron2,c.elevator,c.throttle,c.rudder};
  for(float v:logic)if(!Hil::finite(v))return false;
  convertControlCommandsToPWM();
  for(float v:ActuatorOutput)if(!Hil::finite(v))return false;
  finalizeActuatorPwm(hilVirtualOutputLocked());
  if(aircraftId()==1&&!prepareActuatorCommandsChecked())return false;
  for(unsigned i=0;i<5;++i){const float v=ActuatorOutput[i];if(!Hil::finite(v)||v<0||v>65535||v!=static_cast<int>(v))return false;pwm[i]=uint16_t(v);}
  return true;
}
#endif
