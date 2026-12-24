#include "parameters/control_parameters.h"
#include "config/aircraft_config.h"
#include "actuators/actuator_output.h"
#include "control/control_modes.h"
#include "control/command_generation.h"
#include "config/flight_config.h"
#include "system/flight_lock.h"
#include "actuators/actuator_pwm_limits.h"
#include "actuators/actuator_pwm_mapping.h"
#include "interaircraft_comm/interaircraft_comm.h"
#if !COFLY_BUILD_HIL
#include "actuators/actuator_flexpwm.h"
#endif
#include <control/control_pipeline.h>

// 最终物理 PWM（μs），顺序为副翼1、副翼2、升降舵、油门、方向舵。
float ActuatorOutput[5] = {};

// 本机 SD 保存的软件输出范围；独立驱动范围由 flight_config.h 定义。
int32_t pwm_servo1_min_us = 1000;
int32_t pwm_servo1_max_us = 2000;
int32_t pwm_servo2_min_us = 1000;
int32_t pwm_servo2_max_us = 2000;
int32_t pwm_servo3_min_us = 1000;
int32_t pwm_servo3_max_us = 2000;
int32_t pwm_servo4_min_us = 1000;
int32_t pwm_servo4_max_us = 2000;
int32_t pwm_servo5_min_us = 1000;
int32_t pwm_servo5_max_us = 2000;

int32_t pwm_channel1_rev = -1;
int32_t pwm_channel2_rev = 1;
int32_t pwm_channel3_rev = 1;
int32_t pwm_channel4_rev = 1;
int32_t pwm_channel5_rev = 1;

// 每路独立选择映射，默认使用 min/trim/max 三点插值。
int32_t pwm_channel1_mode = 0;
int32_t pwm_channel2_mode = 0;
int32_t pwm_channel3_mode = 0;
int32_t pwm_channel4_mode = 0;
int32_t pwm_channel5_mode = 0;

// 本机绝对配平/锁定 PWM（μs），默认 1500；开机从本机 SD 卡恢复。
// mode=0 时 trim 同时为映射中位；mode=1 时仅用于上电、锁定及异常回退。
// trim 不随 rev 反向，各机在各自 USB 参数表中校准并保存。
float pwm_channel1_trim = 1500;
float pwm_channel2_trim = 1500;
float pwm_channel3_trim = 1500;
float pwm_channel4_trim = 1500;
float pwm_channel5_trim = 1500;

#if !COFLY_BUILD_HIL
bool attachActuators()
{
  finalizeActuatorPwm(true);
  return ActuatorFlexPwm::begin(ActuatorOutput);
}

// 上电和锁定时的固定物理位置，不应用 rev 或控制量。
void commandSafeActuatorPositions()
{
  finalizeActuatorPwm(true);
  ActuatorFlexPwm::write(ActuatorOutput);
}
#endif

// 只将融合后的归一化指令转换到本机物理 PWM；舵面均下偏为正，rev 仅适配安装方向。
void convertControlCommandsToPWM()
{
  // 每周期使用当前参数计算行程，SD 加载和在线修改后无需刷新缓存。
  ActuatorOutput[0] = actuatorCommandToPwm(commands.local.aileron1, pwm_channel1_rev,
      pwm_servo1_min_us, pwm_channel1_trim, pwm_servo1_max_us, pwm_channel1_mode);
  ActuatorOutput[1] = actuatorCommandToPwm(commands.local.aileron2, pwm_channel2_rev,
      pwm_servo2_min_us, pwm_channel2_trim, pwm_servo2_max_us, pwm_channel2_mode);
  ActuatorOutput[2] = actuatorCommandToPwm(commands.local.elevator, pwm_channel3_rev,
      pwm_servo3_min_us, pwm_channel3_trim, pwm_servo3_max_us, pwm_channel3_mode);
  ActuatorOutput[3] = actuatorCommandToPwm(commands.local.throttle, pwm_channel4_rev,
      pwm_servo4_min_us, pwm_channel4_trim, pwm_servo4_max_us, pwm_channel4_mode);
  ActuatorOutput[4] = actuatorCommandToPwm(commands.local.rudder, pwm_channel5_rev,
      pwm_servo5_min_us, pwm_channel5_trim, pwm_servo5_max_us, pwm_channel5_mode);
}

// 直接将本周期从机逻辑输出打包，不保留额外中间缓存。
bool prepareActuatorCommandsChecked() {
  if (aircraftId() != 1) return true;
  bool valid = true;
  for (unsigned side = 0; side < 2; ++side) {
    AircraftCommandLink *link = side == 0 ? CommandLinks::left : CommandLinks::right;
    if (!link) continue;
    for (unsigned slot = 0; slot < 3; ++slot) {
      const unsigned aircraft = slot * 2 + side;
      const bool accepted = link->setCommandLink(slot, slaveCommands[aircraft]);
      valid = accepted && valid;
    }
  }
  return valid;
}
void prepareActuatorCommands() { (void)prepareActuatorCommandsChecked(); }

// 直接应用已准备好的物理 PWM，再发送或转发机间数据。
void finalizeActuatorPwm(bool locked) {
  // 锁定时直接回到 trim 位置；仅解锁后的控制输出应用软件限幅。
  if (locked)
  {
    ActuatorOutput[0] = static_cast<int>(pwm_channel1_trim);
    ActuatorOutput[1] = static_cast<int>(pwm_channel2_trim);
    ActuatorOutput[2] = static_cast<int>(pwm_channel3_trim);
    ActuatorOutput[3] = static_cast<int>(pwm_channel4_trim);
    ActuatorOutput[4] = static_cast<int>(pwm_channel5_trim);
  }
  else
  {
    ActuatorOutput[0] = limitActuatorPwm(ActuatorOutput[0], pwm_servo1_min_us, pwm_servo1_max_us, static_cast<int>(pwm_channel1_trim));
    ActuatorOutput[1] = limitActuatorPwm(ActuatorOutput[1], pwm_servo2_min_us, pwm_servo2_max_us, static_cast<int>(pwm_channel2_trim));
    ActuatorOutput[2] = limitActuatorPwm(ActuatorOutput[2], pwm_servo3_min_us, pwm_servo3_max_us, static_cast<int>(pwm_channel3_trim));
    ActuatorOutput[3] = limitActuatorPwm(ActuatorOutput[3], pwm_servo4_min_us, pwm_servo4_max_us, static_cast<int>(pwm_channel4_trim));
    ActuatorOutput[4] = limitActuatorPwm(ActuatorOutput[4], pwm_servo5_min_us, pwm_servo5_max_us, static_cast<int>(pwm_channel5_trim));
  }
}

#if !COFLY_BUILD_HIL
void applyAndTransmitActuatorCommands()
{
  finalizeActuatorPwm(isFlightLocked());
  ActuatorFlexPwm::write(ActuatorOutput);

  // if (aircraftIsSingle())
  //   return;
  if (aircraftId() == 1)
  {
    if (CommandLinks::left)
    {
      CommandLinks::left->sendPreparedChildCommands();
    }
    if (CommandLinks::right)
    {
      CommandLinks::right->sendPreparedChildCommands();
    }
  }
  else
  {
    forwardReceivedChildSensors();
    forwardReceivedChildCommands();
  }
}
#endif
