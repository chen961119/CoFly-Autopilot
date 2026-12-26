#pragma once
#include "config/aircraft_config.h"
#include "parameters/parameter_service.h"
#include "system/device_reboot.h"

inline bool controlEnabled() {
  return aircraftConfigurationValid() && !parameterRebootRequired() && !deviceRebootPending();
}
