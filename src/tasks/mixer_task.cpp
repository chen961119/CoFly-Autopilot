#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "tasks/flight_tasks.h"
#include "tasks/scheduler.h"
#include "system/flight_enabled.h"
#include "system/flight_lock.h"
#include "system/flight_clock.h"
#include "control/control_sample.h"
#include "flight_mode_manager/control_modes.h"
#include "mixer/actuators/actuator_output.h"
#include "links/interaircraft_comm.h"
#include "sensors/sensor_calibration.h"
#include <Arduino.h>

// 新结果和独立锁定请求可能同时到达。一次只写一组输出。
void FlightTasks::mixer(ControlSample &mixedInput, uint32_t &lastRevision, bool mix, bool lockRequested) {
  const uint32_t start = ARM_DWT_CYCCNT;
  const bool enabled = controlEnabled();
  // 有新结果时由正常输出路径执行锁定配平。重复通知本身不触发写入。
  if (!mix || !mixAndMapControls(mixedInput, enabled, &lastRevision)) {
    if ((lockRequested && isFlightLocked()) || (mix && !enabled)) {
      commandSafeActuatorPositions();
      acknowledgeCalibrationLock();
    }
    return;
  }
  const uint32_t missed = mixedInput.revision - lastRevision - 1u;
  lastRevision = mixedInput.revision;
  updateFlightClock();
  applyActuatorCommands();
  const uint32_t cyclesPerUs = F_CPU_ACTUAL / 1000000u;
  const uint32_t imuToPwm = isStabilizedMode(mixedInput.intent.mode)
      ? (ARM_DWT_CYCCNT - mixedInput.readCycles) / cyclesPerUs : 0u;
  acknowledgeCalibrationLock();
  if (aircraftId() == 1 && !aircraftIsSingle() && publishChildCommands(mixedInput.revision))
    notifyLinks();
  finishFlightCycle(imuToPwm, (ARM_DWT_CYCCNT - start) / cyclesPerUs, missed);
}
#endif
