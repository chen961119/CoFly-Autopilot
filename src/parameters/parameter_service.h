#pragma once
#include <stddef.h>
#include <stdint.h>

// Called after SD.begin(), before controller/filter initialization.
void initializeParameterService(bool sdReady);
// Event-driven RAM transactions. Durable commands require Storage's acknowledgement.
void pollParameterService();
#if !COFLY_BUILD_HIL
// Flight Mode Manager 在映射待提交时保留新帧，Parameters 完成后再次通知。
bool requestRadioTuning();
void serviceRadioTuning(bool enabled);
#endif
// Only Telemetry consumes the diagnostic queue.
bool takeDiagnosticOutput(char *text, size_t capacity, size_t &length, bool &usbOnly);
// Best-effort complete diagnostic frame on each idle USB/X6 session.
// Busy links drop independently; poll drains accepted frames without blocking.
bool queueDiagnosticOutput(const char *text, size_t length);
bool queueUsbDiagnosticOutput(const char *text, size_t length);
// Keep locked-only, durable transactions locked until verified or rejected.
bool parameterMaintenanceBusy();
class LockedParameterMaintenance {
public:
  LockedParameterMaintenance();
  ~LockedParameterMaintenance();
  explicit operator bool() const { return acquired; }
  LockedParameterMaintenance(const LockedParameterMaintenance &) = delete;
  LockedParameterMaintenance &operator=(const LockedParameterMaintenance &) = delete;
private:
  bool acquired;
};
// True means accepted in RAM; persistence is debounced per medium by 2 seconds.
// EEPROM edits require lock; SD edits and saves are allowed locked or unlocked.
bool saveParameterValue(const char *name, double value);
// Force queued writes before explicit reboot; false blocks reset.
// Disabled SD persistence skips the SD flush and leaves EEPROM independent.
bool flushParameterWrites();
bool parameterWritesPending();
// Latched immediately after changing any reboot-effective parameter in RAM.
bool parameterRebootRequired();
namespace ParameterStore { struct WriteVersion; }
// Both return the revision on the medium selected by the parameter registry.
bool saveRotateCalibrationParameter(float degrees, ParameterStore::WriteVersion &write);
// Validate/apply the full IMU group in RAM; use ordinary delayed persistence.
// All calibration fields must reside in the same medium. True means accepted.
bool saveImuCalibrationParameters(const float *offsets, ParameterStore::WriteVersion &write);
// Parse/validate all CH1-4 MIN/MAX/TRIM/REV values; persist one SD snapshot
// before applying to RAM. Failure leaves the live radio parameters unchanged.
bool saveRadioCalibrationParameters(const char *const *values);
// Returns a protocol error code or nullptr on success (RAM only when SD saving is disabled).
const char *saveRadioTuning(char *const *fields, char *const *levels = nullptr);

struct HilParameterInitReport {
  bool registryValid = false, ready = false;
  bool loadedEEPROM = false, loadedSD = false;
  bool ramOnly = true, needsMigration = false;
};
#if COFLY_BUILD_HIL
bool initializeHilParameterProfile(bool sdReady, HilParameterInitReport &report);

// [HIL CFG 2026-10-28 v2.0] USB由hil_entry唯一接收；配置桥不再读取USB。
// 配置期间复用实飞PARAM READ/SET与EEPROM/SD保存；会话期间拒绝全部PARAM事务。
void setHilParameterConfigurationAllowed(bool allowed);
bool hilParameterConfigurationAllowed();
bool hilParameterServiceBusy();
bool hilParameterStartReady(); // 无事务、无待保存、无重启要求才可建立新会话。
bool submitHilParameterCommand(const char *line);
void pollHilParameterService();
#endif
