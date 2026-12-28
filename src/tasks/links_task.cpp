#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "tasks/flight_tasks.h"
#include "links/interaircraft_comm.h"
#include "control/control_pipeline.h"

void FlightTasks::links(AircraftPeerState &peers) {
  const uint8_t sides = pollFlightLinks(peers);
  if (sides) publishPeerSamples(sides, peers, receivedLinkSides());
}
#endif
