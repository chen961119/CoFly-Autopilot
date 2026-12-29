#include "gps/gps.h"
#include "tasks/flight_tasks.h"

#if USE_GPS_M8N && !COFLY_BUILD_HIL
uint32_t FlightTasks::gps() {
  return Gps::service();
}
#endif
