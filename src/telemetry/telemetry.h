#pragma once
#include <stdint.h>

// Startup initializes the X6 UART. Only Telemetry services the two flight ports.
void beginTelemetryLink();
void telemetry();
uint32_t telemetryDelayMs(uint32_t now);
