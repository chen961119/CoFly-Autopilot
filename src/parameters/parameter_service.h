#pragma once
#include <stddef.h>
#include <stdint.h>

// Called after SD.begin(), before controller/filter initialization.
void initializeParameterService(bool sdReady);
// USB RX/TX, deferred saves and reboot processing; call once per control cycle.
// SD writes are synchronous and run after the debounce delay, locked or unlocked.
void pollParameterService();
// Same protocol on the X6 UART, with independent RX/TX and listing state.
void pollTelemetryParameterService();
// Best-effort complete diagnostic frame on each idle USB/X6 session.
// Busy links drop independently; poll drains accepted frames without blocking.
bool queueDiagnosticOutput(const char *text, size_t length);
// True means accepted in RAM; persistence is debounced per medium by 2 seconds.
// EEPROM edits require lock; SD edits and saves are allowed locked or unlocked.
bool saveParameterValue(const char *name, double value);
// Force queued writes before explicit reboot; false blocks reset.
// Disabled SD persistence skips the SD flush and leaves EEPROM independent.
bool flushParameterWrites();
bool parameterWritesPending();
// Latched immediately after changing any reboot-effective parameter in RAM.
bool parameterRebootRequired();
// Validate/apply the full IMU group in RAM; use ordinary delayed persistence.
// All calibration fields must reside in the same medium. True means accepted.
bool saveImuCalibrationParameters(const float *offsets);
// Parse/validate all CH1-4 MIN/MAX/TRIM/REV values; persist one SD snapshot
// before applying to RAM. Failure leaves the live radio parameters unchanged.
bool saveRadioCalibrationParameters(const char *const *values);
// Returns a protocol error code or nullptr on success (RAM only when SD saving is disabled).
const char *saveRadioTuning(char *const *fields, char *const *levels = nullptr);
