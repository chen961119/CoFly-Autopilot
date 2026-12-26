#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "tasks/flight_tasks.h"
#include "radio/radio_comm.h"

void FlightTasks::radio() {
  pollRadioInput();
  latchRadioInput();
}
#endif
