#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "tasks/flight_tasks.h"
#include "system/flight_enabled.h"
#include "tasks/shared_state.h"
#include "radio/radio_comm.h"
#include "parameters/parameter_service.h"
#include "control/control_pipeline.h"

// 通道及参数一起锁存。需要调参时，先由 Parameters 提交变更再唤醒本任务。
void FlightTasks::flightModeManager() {
  SharedStateGuard guard;
  if (!controlEnabled() || requestRadioTuning()) return;
  updateFlightModeManager(takeNewRadioInput());
}
#endif
