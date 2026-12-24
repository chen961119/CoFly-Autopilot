#if COFLY_BUILD_HIL
#include "hil/hil_entry.h"
#endif
#include "config/aircraft_config.h"
#include "config/serial_config.h"
#include "system/flight_lock.h"
// 飞控入口：仅编排初始化与每周期任务；各模块的状态和实现留在对应模块中。

#include "actuators/actuator_output.h"
#include "allocation/control_allocation.h"
#include "control/control_modes.h"
#include "control/control_pipeline.h"
#include "sensors/filters.h"
#include "diagnostics/firmware_debug.h"
#include "diagnostics/debug_print.h"
#include "system/flight_clock.h"
#include "interface/human_interface.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "logging/logger.h"
#include "parameters/parameter_service.h"
#include "parameters/radio_tuning.h"
#include "radio_comm/radio_comm.h"
#include "sensors/sensor_processing.h"
#include "sensors/sensor_calibration.h"
#include "telemetry/telemetry.h"
#include <Arduino.h>

// 按通信、人机界面、传感器、执行器和控制器的依赖顺序完成上电初始化。
void setup() {
#if COFLY_BUILD_HIL
  hilSetup();
#else

  // 建立串口链路，再初始化传感器、执行器和控制器。
  beginHumanInterfaceLinks();
  initializeFirmwareDebug();
  beginTelemetryLink();
  beginInteraircraftLinks();
  beginStrainSensorLink();
  beginExternalImuLink();

  delay(20);

  initializeHumanInterface();
  initializeLogger();
  displayfilenum();
  initializeParameterService(loggerSdReady());
  initializeCommandLinks();
  initializeSensorLinks();
  initBAROMETER();
  loadRotateSensorOffset();
  initializeRotateSensor();
  loadImuCalibration();
  // prepareActuatorPower();
  displayAircraftIdentity();
  while (!attachActuators()) {
    USBSerial.println("FlexPWM initialization failed, outputs held low. Retrying.");
    delay(1000);
  }

  delay(5);
  radioSetup();
  IMUinit();

  delay(5);
  commandSafeActuatorPositions();

  delay(5);
  // initializeControlAllocation();
  calibrateAirspeedSensor();
  initializeInitialAttitude();
  initializeInitialControlMode();
  initializeControlFilters();
#endif
}

// 执行一次控制周期：采样与估计、生成控制量、输出与记录，最后读取下一周期遥控指令并等待 500 Hz 节拍。
void loop() {
#if COFLY_BUILD_HIL
  hilLoop();
#else

  updateFlightClock();
  updateInertialSensors();
  getairspeed();
  getRotateSensor1();
  pollSensorCalibration();
  ProcessButtonState();
  displayAttitude();
  Strain_read_all();

  if (!aircraftConfigurationValid() || parameterRebootRequired()) {
    setFlightLocked(true);
    commandSafeActuatorPositions();
    RadioTuning::clearActivity();
    runDebugPrints();
    pollParameterService();
    telemetry();
    loopRate(CONTROL_LOOP_RATE_HZ);
    return;
  }

  // getpinvBplusmini();
  receiveSensorData();
  runControlCycle();
  convertControlCommandsToPWM();
  prepareActuatorCommands();
  applyAndTransmitActuatorCommands();
  runDebugPrints();

  logFlightData();

  getCommands(); // 接收值供下一周期控制使用，避免周期中途改变控制输入。
  updateRadioNormalized();
  RadioTuning::update();
  pollParameterService();
  telemetry();

  loopRate(CONTROL_LOOP_RATE_HZ); // 若本周期已超时，loopRate 不会额外等待。
#endif
}
