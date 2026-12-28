#pragma once
#include "links/interaircraft_comm.h"

struct LinkReception {
  AircraftPeerState peers;
  SlaveCommand parent;
  uint32_t receivedAtMs[2]{};
  uint32_t parentMs = 0;
  bool received[2]{};
};
struct LinkTransmission {
  LocalLinkState local;
  SlaveCommand children[CONTROL_AIRCRAFT_SLOTS]{};
  uint32_t generation = 0, commandRevision = 0;
  bool published = false;
};

namespace AircraftLinks {
void reset();
uint8_t receive(LinkReception &rx, uint8_t work);
void send(const LinkTransmission &tx, uint8_t work);
bool needsRetry();
LinkFrameCounts counts();
}
