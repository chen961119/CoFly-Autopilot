#pragma once
#include <stdint.h>

// Startup initializes the X6 UART. Only Telemetry services the two flight ports.
void beginTelemetryLink();
void telemetry();
uint32_t telemetryDelayMs(uint32_t now);

struct GroundContact {
  uint32_t ageMs; // UINT32_MAX when neither session has received a request
  bool sd;
  bool stalled = false;
  bool online() const { return ageMs <= 3000; }
};
GroundContact lastGroundContact();
