#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "tasks/flight_tasks.h"
#include "tasks/shared_state.h"
#include "hmi/human_interface.h"
#include "control/control_sample.h"
#include "config/aircraft_config.h"

// 模式灯、按键不占用显示总线。
void FlightTasks::hmi(const ControlSample &mixedInput) {
  ProcessButtonState();
  if (aircraftConfigurationValid()) {
    FlightMode mode;
    {
      SharedStateGuard guard;
      mode = mixedInput.intent.mode;
    }
    displayFlightModeIndicators(mode);
  }
  {
    Wire1Lock lock;
    serviceDisplayTransfer();
  }
  displayAttitude();
}
#endif
