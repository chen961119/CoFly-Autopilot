#pragma once
#include <stdint.h>

// Notify the hardware output task independently of sensor or controller updates.
#if !COFLY_BUILD_HIL
void requestLockedOutput();
#endif

// Minimum unused stack since boot, in 32-bit words. Read from diagnostics only.
struct FlightStackMargins {
  uint32_t storage, parameter, auxiliary, links, imu, pitch, yaw, roll, equivalentRoll, airspeed, mixer;
};
FlightStackMargins flightStackMargins();

struct ImuPipelineStats {
  uint32_t gyroSamples, accelSamples, fifoResets, imuMissed, publications, airspeedUpdates;
  uint32_t pitchUpdates, yawUpdates, rollUpdates, equivalentRollUpdates;
  uint32_t sampleUs, publishUs;
};
ImuPipelineStats imuPipelineStats();
