#pragma once
#include <stdint.h>
#include "config/hil_config.h"

void startFlightScheduler();

// Notify the hardware output task independently of sensor or controller updates.
#if !COFLY_BUILD_HIL
void requestLockedOutput();
void notifyLinks();
void notifyControllers(uint32_t work);
void notifyParameterTask();
void notifyTelemetryTask();
void notifyFlightModeManager();
#endif

// Minimum unused stack since boot, in 32-bit words. Read from diagnostics only.
struct FlightStackMargins {
  uint32_t storage, parameter, airspeedSensor, rotate, hmi;
  uint32_t links, imuSensor, imuBasedControl, airspeedBasedControl, mixer, radio, flightModeManager;
  uint32_t telemetry, logger, gps;
};
FlightStackMargins flightStackMargins();

struct ImuPipelineStats {
  uint32_t gyroSamples, accelSamples, fifoResets, imuMissed, publications, airspeedReads, airspeedUpdates;
  uint32_t stabilizeUpdates, manualUpdates;
  uint32_t sampleUs, publishUs;
  uint32_t gyroMs, accelMs; // Last nonempty FIFO read for each sensor.
};
ImuPipelineStats imuPipelineStats();
