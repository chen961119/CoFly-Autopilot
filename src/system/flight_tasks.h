#pragma once
#include <stdint.h>

// Notify the hardware output task independently of sensor or controller updates.
#if !COFLY_BUILD_HIL
void requestLockedOutput();
void notifyParameterTask();
void notifyTelemetryTask();
void notifyFlightModeManager();
#endif

// Minimum unused stack since boot, in 32-bit words. Read from diagnostics only.
struct FlightStackMargins {
  uint32_t storage, parameter, airSensor, rotate, strain, barometer, hmi;
  uint32_t links, imu, stabilize, manual, airspeed, mixer, radio, flightModeManager;
  uint32_t telemetry, logger;
};
FlightStackMargins flightStackMargins();

struct ImuPipelineStats {
  uint32_t gyroSamples, accelSamples, fifoResets, imuMissed, publications, airspeedReads, airspeedUpdates;
  uint32_t stabilizeUpdates, manualUpdates, rollUpdates;
  uint32_t sampleUs, publishUs;
};
ImuPipelineStats imuPipelineStats();
