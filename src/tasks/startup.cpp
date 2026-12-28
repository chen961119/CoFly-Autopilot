#include "config/hil_config.h"
#include "tasks/flight_tasks.h"
#include <Arduino.h>

#if !COFLY_BUILD_HIL
#include "config/aircraft_config.h"
#include "config/serial_config.h"
#include "mixer/actuators/actuator_output.h"
#include "flight_mode_manager/control_modes.h"
#include "control/control_pipeline.h"
#include "imu/imu_sampling.h"
#include "imu/filters.h"
#include "diagnostics/firmware_debug.h"
#include "hmi/human_interface.h"
#include "links/interaircraft_comm.h"
#include "logger/logger.h"
#include "tasks/storage_queue.h"
#include "diagnostics/rtos_trace.h"
#include "parameters/parameter_service.h"
#include "radio/radio_comm.h"
#include "parameters/radio_tuning.h"
#include "sensors/sensor_processing.h"
#include "telemetry/telemetry.h"
#include "system/uart_rx.h"

void FlightTasks::initializeHardware() {
  // 建立串口链路，再初始化传感器、执行器和控制器。
  initializeFirmwareDebug();
  beginTelemetryLink();

  initializeHumanInterface();
  // Wait for the same storage owner used in flight, including boot migrations.
  runStorageOperation([](void *) {
    initializeLogger();
#if COFLY_RTOS_TRACE
    RtosTrace::open(loggerSdReady(), loggerFileNumber());
#endif
    initializeParameterService(loggerSdReady());
    return true;
  }, nullptr);
  displayfilenum();
  RadioTuning::publishStatus();
  while (!attachActuators()) delay(1000); // Retry only on FlexPWM initialization failure.
  resetInteraircraftLinks();
  loadImuCalibration();
  displayAircraftIdentity();
  if (aircraftId() == 1) radioSetup();
  commandSafeActuatorPositions();
  if (!UartRx::begin(aircraftId() == 1)) {
    USBSerial.println("UART RX DMA allocation failed; outputs remain locked");
    for (;;) delay(1000);
  }
  if (!beginInteraircraftLinks()) {
    USBSerial.println("CAN FD setup failed; outputs remain locked");
    for (;;) delay(1000);
  }
  while (!Imu::initialize()) {
    USBSerial.println("IMU initialization failed, retrying");
    delay(1000);
  }
  USBSerial.printf("%s initialized\n", Imu::name);
  initializeAuxiliarySensors();
}

// 空速计存在时，等 AirSensor 完成开机校零再初始化控制状态。
void FlightTasks::initializeFlight(ControlSample &mixedInput) {
  initializeInitialAttitude();
  resetControlPipeline();
  // 第一帧混控前也能读取初始模式。保留 revision=0，不产生控制或日志事件。
  if (aircraftConfigurationValid()) mixedInput.intent.mode = readControlIntent({}).mode;
  // The Radio task drains startup DMA events. Until then keep the initialized targets.
  if (aircraftId() == 1) updateFlightModeManager(false);
  initializeControlFilters();
  latchAuxiliarySensors();
}
#endif
