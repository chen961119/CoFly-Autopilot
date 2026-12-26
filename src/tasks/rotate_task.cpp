#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "tasks/flight_tasks.h"
#include "tasks/shared_state.h"
#include "sensors/sensor_processing.h"
#include "sensors/sensor_calibration.h"

void FlightTasks::rotate() {
  {
    Wire1Lock lock;
    getRotateSensor1();
  }
  pollRotateCalibration();
}
#endif
