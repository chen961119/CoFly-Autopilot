#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "tasks/flight_tasks.h"
#include "system/flight_enabled.h"
#include "parameters/parameter_service.h"
#include "parameters/radio_tuning.h"
#include "sensors/sensor_calibration.h"

void FlightTasks::parameters() {
  serviceRadioTuning(controlEnabled());
  serviceCalibrationParameters();
  pollParameterService();
  RadioTuning::publishStatus();
}
#endif
