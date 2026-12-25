// Virtual PWM only. The physical FlexPWM driver is not used by HIL or SIL.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_output.h"
#include "hil/hil_protocol.h"
#include "control/control_pipeline.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "actuators/actuator_output.h"
#include "parameters/control_parameters.h"
#include "config/aircraft_config.h"
namespace {
bool permit=false;
ControlSample mixedInput;
}
const ControlSample &hilMixedInput() { return mixedInput; }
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
bool hilMixVirtualOutput(uint16_t pwm[5]) {
  if (!mixAndMapControls(mixedInput, true)) return false;
  const auto &c = commands.local;
  const float logic[] = {c.aileron1, c.aileron2, c.elevator, c.throttle, c.rudder};
  for (float v : logic) if (!Hil::finite(v)) return false;
  for (float v : ActuatorOutput) if (!Hil::finite(v)) return false;
  finalizeActuatorPwm(hilVirtualOutputLocked());
  for (unsigned i = 0; i < 5; ++i) {
    const float v = ActuatorOutput[i];
    if (!Hil::finite(v) || v < 0 || v > 65535 || v != static_cast<int>(v)) return false;
    pwm[i] = uint16_t(v);
  }
  if (aircraftId() == 1 && !aircraftIsSingle()) publishChildCommands(mixedInput.revision);
  return true;
}
#endif
