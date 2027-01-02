#pragma once
#include <stddef.h>
#include <stdint.h>

#if defined(PLATFORMIO)
#include <cofly_build_git.h>
#elif !defined(COFLY_GIT_COMMIT)
#define COFLY_GIT_COMMIT "unknown"
#endif

// Shares the parameter service's bounded USB/X6 RX/TX; never read a port here.
void handleGroundStationCommand(char *line, char *response, size_t capacity);
void formatGroundData(uint32_t id, char *response, size_t capacity);
void formatGroundConfiguration(uint32_t id, char *response, size_t capacity);

#if !COFLY_BUILD_HIL
// Sample existing diagnostics from the telemetry task. No bus reads or calibration actions.
uint32_t groundCalibrationRevision();
size_t x6GroundSample(bool config, bool requested, uint32_t id, char *dst, size_t size);
#endif

// nullptr means accepted; otherwise returns the protocol error code.
const char *requestGroundCalibration(const char *sensor);
const char *requestGroundSensorSetting(const char *sensor, const char *setting);
