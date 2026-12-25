#include "config/aircraft_config.h"
#include "sensors/sensor_processing.h"
#include "sensors/sensor_calibration.h"
#include "system/flight_lock.h"
#include "system/flight_tasks.h"
#include "parameters/parameter_service.h"
#include "system/device_reboot.h"
#include "system/rtos_sync.h"
#if !COFLY_BUILD_HIL && !defined(COFLY_BUILD_SIL)
#include "logging/flight_storage.h"
#endif

namespace {
bool flightLocked = true;
}

bool isFlightLocked() {
  TaskCriticalSection guard;
  return flightLocked || parameterRebootRequired() || deviceRebootPending();
}
void setFlightLocked(bool locked) {
  TaskCriticalSection guard;
  const bool previous = flightLocked;
  flightLocked = locked || parameterRebootRequired() || deviceRebootPending() ||
    !aircraftConfigurationValid() || !imuCalibrationValid() || sensorCalibrationBusy() || parameterMaintenanceBusy();
#if !COFLY_BUILD_HIL
  if (flightLocked) requestLockedOutput();
#if !defined(COFLY_BUILD_SIL)
  if (previous && !flightLocked) wakeStorage();
#endif
#endif
  (void)previous;
}
