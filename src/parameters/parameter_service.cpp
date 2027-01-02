#include "parameters/parameter_service.h"
#include "tasks/scheduler.h"
#include "telemetry/parameter_channel.h"
#if !COFLY_BUILD_HIL
#include "parameters/x6_parameters.h"
#include "parameters/parameter_sync.h"
#endif
#if COFLY_BUILD_HIL
#include "links/interaircraft_comm.h"
#include "hil/hil_virtual_params.h"
#endif
#include "telemetry/ground_station_service.h"
#include "storage/sd_file_service.h"
#include "config/serial_config.h"
#include "config/aircraft_config.h"
#include "parameters/imu_calibration_integrity.h"
#include "storage/parameter_eeprom.h"
#include "parameters/parameter_indices.h"
#include "parameters/parameter_registry.h"
#include "parameters/control_parameters.h"
#include "parameters/radio_tuning.h"
#include "parameters/actuator_parameter_validation.h"
#include "storage/parameter_storage.h"
#include "storage/parameter_sd.h"
#include "parameters/parameter_text.h"
#include "imu/imu_config.h"
#include "sensors/sensor_processing.h"
#include "sensors/sensor_calibration.h"
#include "system/device_reboot.h"
#include "system/flight_lock.h"
#include "tasks/shared_state.h"
#include "radio/radio_comm.h"
#include <Arduino.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <atomic>

namespace {
constexpr size_t MAX_PARAMETERS = PARAMETER_COUNT_LIMIT;
constexpr size_t LINE_SIZE = ParameterChannel::capacity;
constexpr size_t VALUE_SIZE = PARAMETER_VALUE_SIZE;

bool eepromLoaded[MAX_PARAMETERS];

const FlightParameter *table;
size_t count;
ParameterIndices indices;
bool storageReady;
#if COFLY_BUILD_HIL
// 配置快照保留真正参数值；控制RAM里的两个调试抑制覆盖和临时机号不会被误持久化。
double hilConfiguredValues[MAX_PARAMETERS];
bool hilConfiguration = true;
uint32_t hilSessionId = 0;
bool hilTuning = false, hilSaveFailed = false;
struct UsbEdit {
  bool pending = false, offered = false;
  uint32_t id = 0, started = 0;
  size_t index = 0;
  char record[64]{};
  char value[VALUE_SIZE]{};
};
UsbEdit edit;
#endif
std::atomic<bool> rebootRequired{false};
std::atomic<bool> maintenanceBusy{false};
constexpr unsigned diagnosticDepth = 6;
struct QueuedDiagnostic {
  char text[UsbDiagnosticCapacity];
  uint16_t length;
};
QueuedDiagnostic diagnosticQueue[diagnosticDepth];
unsigned diagnosticRead = 0, diagnosticCount = 0;
enum class StorageNotice { None, Saved, Failed };

// Each link has a private transaction and parameter snapshot.
// No USB traffic is forwarded onto the radio (or vice versa).
struct ParameterSession {
#if COFLY_BUILD_HIL
  char rxLine[LINE_SIZE] = {};
  bool listSimulation = false, listEditable = false;
#endif
  uint32_t epoch = 0;
  char txLine[1536] = {};
  size_t txLength = 0;
  size_t txOffset = 0;
  size_t listIndex = 0;
  bool listing = false;
  uint32_t listId = 0;
  double snapshot[MAX_PARAMETERS] = {};
  StorageNotice sdNotice = StorageNotice::None;
  StorageNotice eeNotice = StorageNotice::None;

  void reset();
  void queueReply(uint32_t id, const char *format, ...);
  void error(uint32_t id, const char *code, const char *message);
  void handleCommand(char *line);
  void prepareNext();
#if !COFLY_BUILD_HIL
  void radioCommand(const uint8_t *raw);
  void radioNext();
  void encodeReply(uint32_t id, int setIndex = -1);
#endif
  void service(ParameterChannel &channel);
};
ParameterSession usbSession, radioSession;
#if !COFLY_BUILD_HIL
X6::ParameterTransfer transfer;
#endif

void storageNotice(ParameterStorage medium, StorageNotice notice) {
  ParameterSession *sessions[] = {&usbSession, &radioSession};
  for (auto *session : sessions) {
    if (medium == ParameterStorage::SD) session->sdNotice = notice;
    else session->eeNotice = notice;
  }
}
double defaults[MAX_PARAMETERS];
// Only the parameter task mutates candidate and the protocol sessions.
double candidate[MAX_PARAMETERS];
const char *loadState = "DEFAULTS";

ParameterSD::MigrationStats loadStats;

using ParameterRecord::parseUnsigned;
bool validValue(size_t index, double value) {
  return validParameterValue(table[index], value);
}

bool parseValue(size_t index, const char *text, double &value) {
  return ParameterRecord::parseValue(table[index], text, value) && validValue(index, value);
}
void formatValue(size_t index, double value, char *text, size_t capacity) {
  ParameterRecord::formatValue(table[index], value, text, capacity);
}

#if !COFLY_BUILD_HIL
bool tuningPending = false;
int32_t pendingPitchController = -1;
#if COFLY_AIRCRAFT_COUNT == 3
// After explicit configuration, A's live flight command must not undo a local
// setting or make an incoming parameter write look like another local edit.
bool pitchConfigured = false;
void noteExplicitPitch(size_t i) {
  if (table[i].integer == &ControlParameters::pitch_controller) pitchConfigured = true;
}
#endif

bool affectsFlightMode(const FlightParameter &p) {
  using namespace ControlParameters;
  return p.integer == &flight_mode || p.integer == &brake_enabled ||
         p.integer == &pitch_controller || p.integer == &roll_controller ||
         p.integer == &airspeed_control_enabled || p.value == &maxRoll ||
         p.value == &maxPitch || p.value == &maxYawRate ||
         p.value == &Trim_pitch_angle || p.value == &configurationAngle;
}
#endif

enum class WriteSource { Local, Can };

void applyCandidateParameters(bool reloadImu = false, bool rebinding = false,
                              WriteSource source = WriteSource::Local) {
#if !COFLY_BUILD_HIL
  bool normalize = false, refreshMode = false;
#endif
  SharedStateGuard guard;
  for (size_t i = 0; i < count; ++i) {
#if COFLY_BUILD_HIL
    const bool changed = hilConfiguredValues[i] != candidate[i];
    if (table[i].effect == ParameterEffect::Reboot && changed) rebootRequired = true;
    // 未显式修改的重启参数保留RAM覆盖（例如临时A身份），不因修改一个PID而偷偷换机号。
    if (table[i].effect != ParameterEffect::Reboot || changed) table[i].writeRuntime(candidate[i]);
    hilConfiguredValues[i] = candidate[i];
#else
    const auto &p = table[i];
    if (p.read() == candidate[i]) continue;
    if (p.effect == ParameterEffect::Reboot) rebootRequired = true;
    normalize |= !strcmp(p.group, "Radio");
    refreshMode |= affectsFlightMode(p);
    p.writeRuntime(candidate[i]);
#if COFLY_AIRCRAFT_COUNT == 3
    if (source == WriteSource::Local) ParameterSync::local.queue(p);
#endif
#endif
  }
#if COFLY_BUILD_HIL
  commandLinkDebugSetting() = 0;
  sensorLinkDebugSetting() = 0;
#endif
  if (rebootRequired)
    setFlightLocked(true);
  if (reloadImu)
    loadImuCalibration();
#if !COFLY_BUILD_HIL
  if (normalize) refreshRadioNormalization();
  // 映射整组替换时，等 resolve 和通道状态发布完成后再唤醒。
  if (!rebinding && (normalize || refreshMode)) notifyFlightModeManager();
#endif
}

void collectStorageResults() {
  for (const auto medium : {ParameterStorage::EEPROM, ParameterStorage::SD}) {
    const auto result = ParameterStore::takeResult(medium);
    if (result == ParameterStore::Result::None) continue;
    const bool success = result == ParameterStore::Result::Saved;
    if (medium == ParameterStorage::SD && success) loadState = "SAVED";
    if (result == ParameterStore::Result::MigrationPending) loadState = "MIGRATION_PENDING";
    storageNotice(medium, success ? StorageNotice::Saved : StorageNotice::Failed);
  }
}

void markParameterWrites(bool sd, bool ee) {
  if (sd) {
    ParameterStore::changed(ParameterStorage::SD);
    storageNotice(ParameterStorage::SD, StorageNotice::None);
  }
  if (ee) {
    ParameterStore::changed(ParameterStorage::EEPROM);
    storageNotice(ParameterStorage::EEPROM, StorageNotice::None);
  }
}

bool requiresFlightLock(const FlightParameter &parameter) {
  // A remote binding change follows the same lock requirement as RC_MAP.
  return parameter.storage == ParameterStorage::EEPROM || !strcmp(parameter.group, "RC tuning");
}

enum class SaveResult { Rejected, Pending, Saved };
SaveResult saveOne(size_t index, double value, WriteSource source = WriteSource::Local) {
#if COFLY_BUILD_HIL
  if (!hilConfiguration) return SaveResult::Rejected;
#endif
  if (index >= count || !validValue(index, value))
    return SaveResult::Rejected;
  if (table[index].readOnly && !(source == WriteSource::Can && table[index].storage == ParameterStorage::SD))
    return SaveResult::Rejected;
  if (!table[index].integer)
    value = static_cast<float>(value);
  if (requiresFlightLock(table[index]) && !isFlightLocked())
    return SaveResult::Rejected;
  for (size_t i = 0; i < count; ++i)
    candidate[i] = table[i].read();
#if COFLY_BUILD_HIL
  memcpy(candidate, hilConfiguredValues, count * sizeof(double));
#endif
  candidate[index] = value;
  if (!validActuatorPwmParameters(table, count, candidate, indices.actuators))
    return SaveResult::Rejected;
  const size_t idIndex = indices.aircraftId;
  if (idIndex < count && !validAircraftConfiguration(candidate[idIndex]))
    return SaveResult::Rejected;
  const bool calibrationOffset = indices.isImuOffset(index);
  const size_t marker = indices.imuValid;
  if (calibrationOffset && marker == count)
    return SaveResult::Rejected;
#if COFLY_BUILD_HIL
  if (hilConfiguredValues[index] == value)
#else
  if (table[index].read() == value)
#endif
    return ParameterStore::dirty(table[index].storage)
               ? SaveResult::Pending
               : SaveResult::Saved;
  // Both immediate values and next-boot settings enter RAM before delayed I/O.
  if (calibrationOffset) {
    candidate[marker] = 0;
  }
  {
    SharedStateGuard guard;
    if (requiresFlightLock(table[index]) && !isFlightLocked())
      return SaveResult::Rejected;
    applyCandidateParameters(calibrationOffset, false, source);
  }
#if !COFLY_BUILD_HIL && COFLY_AIRCRAFT_COUNT == 3
  if (source == WriteSource::Can && !strcmp(table[index].group, "RC tuning")) {
    RadioTuning::resolve(table, count, true);
    RadioTuning::publishStatus();
    notifyFlightModeManager();
  }
#endif
  // Initialization enforces one medium for the entire IMU group, including its marker.
  // Keep unsaved edits in RAM while disabled. Re-enable starts a fresh debounce interval.
  if (table[index].integer == &ParameterSD::saveEnabled && ParameterSD::saveEnabled && ParameterStore::dirty(ParameterStorage::SD))
    markParameterWrites(true, false);
  markParameterWrites(table[index].storage == ParameterStorage::SD,
                      table[index].storage == ParameterStorage::EEPROM);
  return SaveResult::Pending;
}

#if !COFLY_BUILD_HIL
void servicePitchControllerSync() {
  int32_t value;
  {
    SharedStateGuard guard;
    value = pendingPitchController;
  }
  if (value < 0) return;
#if COFLY_AIRCRAFT_COUNT == 3
  if (!pitchConfigured && value != ControlParameters::pitch_controller)
#else
  if (value != ControlParameters::pitch_controller)
#endif
    saveOne(findParameterIndex(table, count, "pitch_controller"), value, WriteSource::Can);
  // 提交期间 Links 可能已收到反向切换，保留新请求及其唤醒通知。
  SharedStateGuard guard;
  if (pendingPitchController == value) pendingPitchController = -1;
}
#endif

void ParameterSession::queueReply(uint32_t id, const char *format, ...) {
  txOffset = 0;
  int prefix = snprintf(txLine, sizeof(txLine), "@COFLY\t%lu\t", static_cast<unsigned long>(id));
  va_list args;
  va_start(args, format);
  int body = vsnprintf(txLine + prefix, sizeof(txLine) - prefix - 2, format, args);
  va_end(args);
  if (body < 0 || static_cast<size_t>(body) >= sizeof(txLine) - prefix - 2) {
    body = snprintf(txLine + prefix, sizeof(txLine) - prefix - 2,
                    "ERROR\tINTERNAL\tResponse too long");
  }
  txLength = prefix + body;
  txLine[txLength++] = '\n';
  txLine[txLength] = '\0';
}

void ParameterSession::error(uint32_t id, const char *code, const char *message) {
  queueReply(id, "ERROR\t%s\t%s", code, message);
}

#if COFLY_BUILD_HIL
FLASHMEM __attribute__((noinline))
#endif
void ParameterSession::handleCommand(char *line) {
#if !COFLY_BUILD_HIL
  if (!strncmp(line, "SD ", 3) || !strncmp(line, "SD\t", 3)) {
    // USB file requests go directly to Storage.
    error(0, "USB_REQUIRED", "SD files require USB");
    return;
  }
  if (!strncmp(line, "GCS ", 4) || !strncmp(line, "GCS\t", 4)) {
    handleGroundStationCommand(line, txLine, sizeof(txLine));
    txLength = strlen(txLine);
    return;
  }
#endif
  char *tokens[7];
  size_t tokenCount = 0;
  char *save;
  for (char *p = strtok_r(line, " \t", &save); p; p = strtok_r(nullptr, " \t", &save)) {
    if (tokenCount == 7) {
      error(0, "SYNTAX", "Too many arguments");
      return;
    }
    tokens[tokenCount++] = p;
  }
  if (tokenCount == 0)
    return;
  if (strcmp(tokens[0], "PARAM") || tokenCount < 2) {
    error(0, "UNKNOWN_COMMAND", "Use PARAM HELP");
    return;
  }
  uint32_t id = 0;
  if (tokenCount >= 3 && !parseUnsigned(tokens[2], id)) {
    error(0, "SYNTAX", "Request ID must be uint32");
    return;
  }
#if COFLY_BUILD_HIL
  // A SET from the station is tied to the table it read. A delayed edit after
  // Stop must never fall through to the idle board's persistent configuration.
  if (!strcmp(tokens[1], "SET") && tokenCount == 6) {
    uint32_t target;
    if (!parseUnsigned(tokens[5], target) || target != hilSessionId) {
      error(id, "SESSION_CHANGED", "Refresh the current parameter table");
      return;
    }
    --tokenCount;
  }
#endif
  if (!strcmp(tokens[1], "HELP") && tokenCount <= 3) {
    queueReply(id, "HELP\tPARAM READ [id]; PARAM SET id name value; PARAM RESET_SD id CONFIRM; PARAM HELP [id]");
  } else if (!strcmp(tokens[1], "READ") && tokenCount <= 3) {
#if COFLY_BUILD_HIL
    listSimulation = !hilConfiguration;
    listEditable = hilUsbTuningAvailable();
#endif
    for (size_t i = 0; i < count; ++i)
#if COFLY_BUILD_HIL
      snapshot[i] = listSimulation ? table[i].read() : hilConfiguredValues[i];
#else
      snapshot[i] = table[i].read();
#endif
    listId = id;
    listIndex = 0;
    listing = true;
#if COFLY_BUILD_HIL
    if (listSimulation) {
      const bool linked = Hil::parametersActive();
      queueReply(id, "BEGIN\t%s\t%u\t%s\t%s\t%lu", ParameterText::VERSION,
                 unsigned(count), linked ? "PC" : "SIM_RAM",
                 hilSaveFailed ? "PC_FAILED" : linked && ParameterSD::saveEnabled ? "LIVE" : "RAM_ONLY",
                 static_cast<unsigned long>(hilSessionId));
      return;
    }
#endif
    queueReply(id, "BEGIN\t%s\t%u\t%s\t%s\t%u\t%u\t%u\t%u", ParameterText::VERSION,
               static_cast<unsigned>(count), storageReady ? "SD_READY" : "NO_SD",
               !ParameterSD::saveEnabled ? "RAM_ONLY" : parameterWritesPending() ? "PENDING" : loadState,
               static_cast<unsigned>(loadStats.matched),
               static_cast<unsigned>(loadStats.defaultsUsed),
               static_cast<unsigned>(loadStats.skipped), static_cast<unsigned>(MAX_PARAMETER_NAME));
  } else if (!strcmp(tokens[1], "RESET_SD")) {
#if COFLY_BUILD_HIL
    error(id, "HIL_READ_ONLY", "RESET_SD disabled in HITL");
    return;
#else
    if (tokenCount != 4 || strcmp(tokens[3], "CONFIRM")) {
      error(id, "SYNTAX", "Use PARAM RESET_SD id CONFIRM");
      return;
    }
    LockedParameterMaintenance transaction;
    if (!transaction) {
      error(id, "LOCK_REQUIRED", "Lock aircraft before restoring SD defaults");
      return;
    }
    if (sdFileSessionActive() || sensorCalibrationBusy()) {
      error(id, "BUSY", "Close SD file session and finish sensor calibration first");
      return;
    }
    if (!ParameterSD::saveEnabled) {
      error(id, "SD_DISABLED", "Enable sd_param_save_enabled before restoring defaults");
      return;
    }
    if (!storageReady) {
      error(id, "NO_SD", "SD card unavailable; RAM unchanged");
      return;
    }
    size_t resetCount = 0;
    for (size_t i = 0; i < count; ++i) {
      const bool onSD = table[i].storage == ParameterStorage::SD;
      // Registry defaults are independent of the aircraft ID and saved calibration.
      candidate[i] = onSD ? table[i].defaultValue : table[i].read();
      if (onSD) ++resetCount;
      if (!validValue(i, candidate[i])) {
        error(id, "SAVE_FAILED", "Default configuration invalid; RAM unchanged");
        return;
      }
    }
    if (!validActuatorPwmParameters(table, count, candidate, indices.actuators) ||
        !validAircraftConfiguration(candidate[indices.aircraftId])) {
      error(id, "SAVE_FAILED", "Default configuration invalid; RAM unchanged");
      return;
    }
    // Persist and verify one complete snapshot before touching live values.
    // Do not use persist(): retiring migration sources would also write EEPROM.
    if (!ParameterStore::commitSD(candidate)) {
      error(id, "SAVE_FAILED", "SD default snapshot write failed; RAM unchanged");
      return;
    }
    applyCandidateParameters(table[indices.imuValid].storage == ParameterStorage::SD, true);
    RadioTuning::resolve(table, count);
    RadioTuning::publishStatus();
    notifyFlightModeManager();

    storageNotice(ParameterStorage::SD, StorageNotice::Saved);
    loadState = "SAVED";
    queueReply(id, "RESET_SD\t%u\tSAVED", static_cast<unsigned>(resetCount));
#endif
  } else if (!strcmp(tokens[1], "SET") && tokenCount == 5) {
    const size_t index = findParameterIndex(table, count, tokens[3]);
    if (index == count) {
      error(id, "UNKNOWN_PARAMETER", "Parameter not registered");
      return;
    }
    double value;
    if (!parseValue(index, tokens[4], value)) {
      error(id, "RANGE", "Value must be finite and within parameter bounds");
      return;
    }
    if (table[index].readOnly) {
      error(id, "READ_ONLY", "Read-only parameter managed by firmware");
      return;
    }
#if COFLY_BUILD_HIL
    if (!hilConfiguration) {
      const auto &p = table[index];
      if (!hilUsbTuningAvailable() || !Hil::editableInSession(p)) {
        error(id, "READ_ONLY", "Not editable in this simulation");
        return;
      }
      edit = {};
      formatValue(index, value, edit.value, sizeof(edit.value));
      const int n = snprintf(edit.record, sizeof(edit.record), "%s:%s=%s", p.name, p.type(), edit.value);
      if (n < 0 || size_t(n) >= sizeof(edit.record)) {
        error(id, "RANGE", "Value too long");
        return;
      }
      edit.id = id;
      edit.index = index;
      edit.started = millis();
      edit.pending = true;
      return;
    }
#endif
    if (requiresFlightLock(table[index]) && !isFlightLocked()) {
      error(id, "LOCK_REQUIRED", "Lock aircraft before changing EEPROM parameters");
      return;
    }
    if (table[index].storage == ParameterStorage::SD && (!storageReady || !ParameterSD::saveEnabled) &&
        table[index].effect == ParameterEffect::Reboot) {
      error(id, ParameterSD::saveEnabled ? "NO_SD" : "SD_DISABLED", "SD writes unavailable; RAM unchanged");
      return;
    }
    const SaveResult result = saveOne(index, value);
    if (result == SaveResult::Rejected) {
      error(id, "SAVE_FAILED", "Configuration invalid; parameter unchanged");
      return;
    }
#if !COFLY_BUILD_HIL && COFLY_AIRCRAFT_COUNT == 3
    noteExplicitPitch(index);
#endif
    char formatted[VALUE_SIZE];
    formatValue(index, value, formatted, sizeof(formatted));
    queueReply(id, "OK\t%s\t%s\t%s\t%s", table[index].name, table[index].type(), formatted,
               table[index].storage == ParameterStorage::SD && !ParameterSD::saveEnabled ? "RAM_ONLY" :
               result == SaveResult::Saved ? "SAVED" : "PENDING");
  } else {
    error(id, "SYNTAX", "Use PARAM HELP for supported commands");
  }
}
} // namespace

#if COFLY_BUILD_HIL
FLASHMEM __attribute__((noinline))
#endif
static void initializeParametersWithPolicy(bool sdReady, bool allowWriteBack, HilParameterInitReport *report) {
  if (report) *report = HilParameterInitReport{};
  rebootRequired = false;
  usbSession.reset();
  radioSession.reset();
  table = flightParameterTable(count);
#if COFLY_BUILD_HIL
  ParameterStore::initialize(table, count, hilConfiguredValues);
#else
  ParameterStore::initialize(table, count);
#endif
  storageReady = sdReady && count > 0 && count <= MAX_PARAMETERS;
  if (!count || count > MAX_PARAMETERS) {
    count = 0;
    return;
  }
  for (size_t i = 0; i < count; ++i) {
    if (!validParameterName(table[i].name) ||
        !validValue(i, table[i].defaultValue)) {
      count = 0;
      return;
    }
    for (size_t j = 0; j < i; ++j)
      if (!strcmp(table[j].name, table[i].name)) {
        count = 0;
        return;
      }
  }
  if (!indices.initialize(table, count)) {
    count = 0;
    storageReady = false;
    return;
  }
  // A complete calibration is stored in one snapshot. Moving the whole group
  // between SD and EEPROM is supported; splitting it across media is not.
  const auto calibrationStorage = table[indices.imuValid].storage;
  // Cached positions remain valid regardless of registry row order.
  for (unsigned member = 0; member < IMU_CALIBRATION_OFFSET_COUNT + 3; ++member) {
    const size_t index = indices.imuMember(member);
    if (index == count || table[index].storage != calibrationStorage) {
      USBSerial.printf("[PARAM] IMU calibration parameters must share one storage medium\n");
      count = 0;
      storageReady = false;
      return;
    }
  }
  loadState = "DEFAULTS";
  loadStats = {0, count, 0};
  const bool haveEEPROM = initializeEEPROMParameters(table, count);
  for (size_t i = 0; i < count; ++i) {
    defaults[i] = table[i].defaultValue;
    eepromLoaded[i] = readEEPROMParameter(table[i], defaults[i]);
    if (!validValue(i, defaults[i])) {
      defaults[i] = table[i].defaultValue;
      eepromLoaded[i] = false;
    }
  }
  for (size_t i = 0; i < count; ++i)
    candidate[i] = table[i].defaultValue;
  if (!validActuatorPwmParameters(table, count, candidate, indices.actuators)) {
    count = 0;
    storageReady = false;
    return;
  }
  for (size_t i = 0; i < count; ++i)
    table[i].write(defaults[i]);
  bool needsMigration = false;
  ParameterSD::initialize(storageReady, table, count, defaults, validValue);
  const bool loadedSD = ParameterSD::load(candidate, needsMigration, loadStats);
  if (!loadedSD)
    memcpy(candidate, defaults, count * sizeof(double));
  // Old cards have no mapping rows. Never combine a partial mapping with default endpoints.
  if (loadedSD) {
    for (const auto &slot : indices.radioTuning) {
      // Cards predating LEVELS keep their saved continuous mappings.
      if (!ParameterSD::hasRecord(slot[3])) candidate[slot[3]] = 0;
      if (ParameterSD::hasRecord(slot[0]) && ParameterSD::hasRecord(slot[1]) &&
          ParameterSD::hasRecord(slot[2])) continue;
      for (size_t index : slot) candidate[index] = table[index].defaultValue;
      needsMigration = true;
    }
  }
  bool completeCalibration = true;
  for (size_t i = 0; i < count; ++i) {
    if (table[i].integer == &ParameterSD::saveEnabled ||
        (table[i].storage == ParameterStorage::EEPROM && eepromLoaded[i]))
      candidate[i] = defaults[i];
    if (indices.isImuCalibration(i) && !eepromLoaded[i] &&
        !ParameterSD::hasRecord(i))
      completeCalibration = false;
    if (indices.isImuCalibration(i) &&
        table[i].storage == ParameterStorage::SD && !ParameterSD::hasRecord(i) &&
        !hasEEPROMMigrationSource(table[i]))
      completeCalibration = false;
  }
  const size_t calibrationMarker = indices.imuValid;
  if (completeCalibration) {
    float offsets[IMU_CALIBRATION_OFFSET_COUNT];
    for (unsigned i = 0; i < IMU_CALIBRATION_OFFSET_COUNT; ++i)
      offsets[i] = candidate[indices.imuOffsets[i]];
    if (candidate[indices.imuChecksum] !=
        imuCalibrationFingerprint(offsets, candidate[indices.imuModel]))
      completeCalibration = false;
  }
  if (!completeCalibration && calibrationMarker < count)
    candidate[calibrationMarker] = 0;
  const size_t idIndex = indices.aircraftId;
  if (table[idIndex].storage == ParameterStorage::SD && !ParameterSD::hasRecord(idIndex) &&
      !hasEEPROMMigrationSource(table[idIndex]))
    candidate[idIndex] = 0;
  if (!validAircraftConfiguration(candidate[idIndex])) {
    candidate[idIndex] = 0;
  }
  // A damaged channel must not discard another channel's valid calibration.
  for (const auto &a : indices.actuators) {
    if (validActuatorPwmChannel(table, count, candidate, a)) continue;
    if (candidate[a.minimum] > candidate[a.maximum]) {
      candidate[a.minimum] = table[a.minimum].defaultValue;
      candidate[a.maximum] = table[a.maximum].defaultValue;
    }
    if (candidate[a.mode] == 0 &&
        (candidate[a.trim] < candidate[a.minimum] || candidate[a.trim] > candidate[a.maximum]))
      candidate[a.trim] = constrain(table[a.trim].defaultValue, candidate[a.minimum], candidate[a.maximum]);
    needsMigration = true;
    USBSerial.printf("[PARAM] Repaired actuator PWM calibration for %s\n", table[a.trim].name);
  }
  const bool eeSaved = allowWriteBack && saveEEPROMParameters(candidate);
  if (allowWriteBack && !eeSaved) {
    candidate[idIndex] = 0;
    candidate[indices.imuValid] = 0;
    loadState = "EEPROM_ERROR";
  }
  for (size_t i = 0; i < count; ++i)
    table[i].write(candidate[i]);
  if (eeSaved) {
    loadState = (loadedSD || haveEEPROM) ? "LOADED" : "DEFAULTS";
    // A storage move may need SD serialization even if the old schema otherwise matches.
    bool missingSD = false;
    for (size_t i = 0; i < count; ++i)
      if (table[i].storage == ParameterStorage::SD && !ParameterSD::hasRecord(i) && eepromLoaded[i])
        missingSD = true;
    if (storageReady && (needsMigration || missingSD)) {
      if (!ParameterSD::saveEnabled) {
        markParameterWrites(true, false);
        loadState = "MIGRATION_PENDING";
      } else if (!ParameterStore::migrateSD(candidate))
        loadState = "MIGRATION_PENDING";
      else
        loadState = "MIGRATED";
    }
  }
#if COFLY_BUILD_HIL
  memcpy(hilConfiguredValues, candidate, count * sizeof(double));
  hilConfiguration = true;
#endif
  if (!allowWriteBack) loadState = "HIL_EXPLICIT_SAVE";
  RadioTuning::resolve(table, count);
  activateAircraftConfiguration();
  if (report) {
    report->registryValid = table && count && count <= MAX_PARAMETERS;
    report->ready = report->registryValid && aircraftConfigurationValid();
    report->loadedEEPROM = haveEEPROM;
    report->loadedSD = loadedSD;
    report->ramOnly = !allowWriteBack;
    report->needsMigration = needsMigration;
    for (size_t i = 0; i < count; ++i)
      if (table[i].storage == ParameterStorage::SD && !ParameterSD::hasRecord(i) && eepromLoaded[i])
        report->needsMigration = true;
  }
  USBSerial.printf("[PARAM] %s; EEPROM %s; aircraft %s/%d\n", loadState, eepromParameterState(),
                   aircraftName(), aircraftCount());
}

void initializeParameterService(bool sdReady) {
  initializeParametersWithPolicy(sdReady, true, nullptr);
#if !COFLY_BUILD_HIL
  transfer.initialize(table,count);
#if COFLY_AIRCRAFT_COUNT == 3
  pitchConfigured = false;
  auto &sync = ParameterSync::local;
  sync.begin(table, aircraftConfigurationValid() ? count : 0);
  if (sync.ready()) {
    ParameterSD::loadSync();
    pitchConfigured = sync.selected(findParameterIndex(table, count, "pitch_controller"));
  }
#endif
#endif
}
#if COFLY_BUILD_HIL
bool initializeHilParameterProfile(bool sdReady, HilParameterInitReport &report) {
  initializeParametersWithPolicy(sdReady, false, &report);
  return report.ready;
}
#endif

#if !COFLY_BUILD_HIL
void parameterSyncCommand(uint32_t id, const char *name, const char *flag, char *out, size_t capacity) {
  const char *error = "UNSUPPORTED";
#if COFLY_AIRCRAFT_COUNT == 3
  auto &sync = ParameterSync::local;
  if (sync.ready() && !parameterRebootRequired()) {
    const size_t index = findParameterIndex(table, count, name);
    if (name && (!sync.eligible(index) || !flag || (strcmp(flag,"1") && strcmp(flag,"0")))) {
      error = "SYNC_INVALID";
    } else if (name && *flag == '1' && !sync.selected(index) && sync.full()) {
      error = "SYNC_FULL";
    } else {
      if (name && sync.select(index, *flag == '1')) {
        if (*flag == '1') noteExplicitPitch(index);
        markParameterWrites(true, false);
      }
      char allowed[ParameterSync::maskBytes], checked[ParameterSync::maskBytes];
      uint32_t names;
      sync.masks(allowed, checked, names);
      char value[VALUE_SIZE]{};
      const bool showValue = name && *flag == '1';
      if (showValue) formatValue(index, table[index].read(), value, sizeof(value));
      snprintf(out, capacity, "@COFLY\t%lu\tSYNC\tallowed=%s\tchecked=%s\tnames=%lu\tlimit=%u\tstorage=%s%s%s%s%s\n",
               (unsigned long)id, allowed, checked, (unsigned long)names,
               static_cast<unsigned>(ParameterSync::capacity),
               !storageReady || !ParameterSD::saveEnabled ? "RAM_ONLY" :
               ParameterStore::dirty(ParameterStorage::SD) ? "PENDING" : "SAVED",
               showValue ? "\tname=" : "",
               showValue ? name : "", showValue ? "\tvalue=" : "", value);
      return;
    }
  }
#else
  (void)name; (void)flag;
#endif
  snprintf(out, capacity, "@COFLY\t%lu\tERROR\t%s\tParameter synchronization unavailable\n",
           (unsigned long)id, error);
}

void requestPitchControllerSync(int32_t value) {
  if (aircraftId() < 2 || (value != 0 && value != 1)) return;
  {
    SharedStateGuard guard;
    if (pendingPitchController == value ||
        (pendingPitchController < 0 && ControlParameters::pitch_controller == value)) return;
    pendingPitchController = value;
  }
  notifyParameterTask();
}

bool requestRadioTuning() {
  SharedStateGuard guard;
  if (tuningPending) return true;
  if (!RadioTuning::inputChanged()) return false;
  tuningPending = true;
  notifyParameterTask();
  return true;
}

void serviceRadioTuning(bool enabled) {
  {
    SharedStateGuard guard;
    if (!tuningPending) return;
  }
  if (!enabled) RadioTuning::clearActivity();
  else if (RadioTuning::update()) markParameterWrites(true, false);
  // 即使开关位置被量化到原值，也要让本帧杆量继续传递。
  SharedStateGuard guard;
  tuningPending = false;
  notifyFlightModeManager();
}
#endif

bool saveParameterValue(const char *name, double value) {
  return saveOne(findParameterIndex(table, count, name), value) != SaveResult::Rejected;
}
const char *saveRadioTuning(char *const *fields, char *const *levels) {
  LockedParameterMaintenance transaction;
  if (!transaction) return isFlightLocked() ? "BUSY" : "LOCK_REQUIRED";
  if (sensorCalibrationBusy() || sdFileSessionActive()) return "BUSY";
  if (!table || !count) return "NOT_READY";
  RadioTuning::Binding proposed[RadioTuning::Count];
  // Commit all mappings together so channels can be swapped without an intermediate conflict.
  for (size_t i = 0; i < count; ++i) candidate[i] = table[i].read();
  if (const char *error = RadioTuning::stageBindings(table, count, fields, proposed, levels, candidate))
    return error;
  for (unsigned slot = 0; slot < RadioTuning::Count; ++slot) {
    const auto &indicesForSlot = indices.radioTuning[slot];
    candidate[indicesForSlot[0]] = proposed[slot].key;
    candidate[indicesForSlot[1]] = proposed[slot].low;
    candidate[indicesForSlot[2]] = proposed[slot].high;
    candidate[indicesForSlot[3]] = proposed[slot].levels;
  }
  for (size_t i = 0; i < count; ++i)
    if (!validValue(i, candidate[i])) return "RANGE";
  // A board started without SD can still use the full validated mapping in RAM.
  // Keep the verified, atomic write when a mounted card is available.
  const bool saveNow = ParameterSD::saveEnabled && storageReady;
  if (saveNow && !ParameterStore::commitSD(candidate)) return "SAVE_FAILED";
  applyCandidateParameters(false, true);
  RadioTuning::resolve(table, count);
  const bool changedDuringSave = RadioTuning::update();
  RadioTuning::publishStatus();
#if !COFLY_BUILD_HIL
  notifyFlightModeManager();
#endif
  if (!saveNow || changedDuringSave) {
    markParameterWrites(true, false);
    return nullptr;
  }

  storageNotice(ParameterStorage::SD, StorageNotice::Saved);
  loadState = "SAVED";
  return nullptr;
}

bool saveRadioCalibrationParameters(const char *const *values) {
  LockedParameterMaintenance transaction;
  if (!ParameterSD::saveEnabled || !transaction || sensorCalibrationBusy() || sdFileSessionActive() ||
      !table || !count || !storageReady || !values)
    return false;
  for (size_t i = 0; i < count; ++i) candidate[i] = table[i].read();
  for (unsigned channel = 0; channel < 4; ++channel) {
    double group[4];
    for (unsigned field = 0; field < 4; ++field) {
      const size_t index = indices.radioCalibration[channel][field];
      if (index == count || table[index].readOnly || table[index].storage != ParameterStorage::SD ||
          !parseValue(index, values[channel * 4 + field], group[field])) return false;
      candidate[index] = group[field];
    }
    const float deadzone = radioChannelParameters[channel].deadzone;
    if (group[1] - group[0] < 400 || group[2] - group[0] <= deadzone ||
        group[1] - group[2] <= deadzone) return false;
  }
  // Write and read back the complete snapshot before changing live values.
  if (!ParameterStore::commitSD(candidate)) return false;
  applyCandidateParameters();

  storageNotice(ParameterStorage::SD, StorageNotice::Saved);
  loadState = "SAVED";
  return true;
}
bool flushParameterWrites() {
  return ParameterStore::flush();
}
bool parameterRebootRequired() {
  return rebootRequired;
}

bool parameterWritesPending() {
  return (ParameterSD::saveEnabled && ParameterStore::dirty(ParameterStorage::SD)) ||
         ParameterStore::dirty(ParameterStorage::EEPROM);
}

bool saveRotateCalibrationParameter(float degrees, ParameterStore::WriteVersion &write) {
  const size_t index = findParameterIndex(table, count, "mt6701_zero");
  if (saveOne(index, degrees) == SaveResult::Rejected) return false;
  write = ParameterStore::currentVersion(table[index].storage);
  return true;
}

bool saveImuCalibrationParameters(const float *offsets, ParameterStore::WriteVersion &write) {
  if (!table || !count || !offsets || !isFlightLocked())
    return false;
  for (size_t i = 0; i < count; ++i)
    candidate[i] = table[i].read();
  for (unsigned j = 0; j < IMU_CALIBRATION_OFFSET_COUNT; ++j) {
    const size_t i = indices.imuOffsets[j];
    if (i == count || !validValue(i, offsets[j]))
      return false;
    candidate[i] = offsets[j];
  }
  const size_t marker = indices.imuValid, model = indices.imuModel,
               fingerprint = indices.imuChecksum;
  if (marker == count || model == count || fingerprint == count)
    return false;
  candidate[model] = Imu::calibrationModel;
  candidate[fingerprint] = imuCalibrationFingerprint(offsets, Imu::calibrationModel);
  candidate[marker] = 1;
  bool sd = false, ee = false;
  for (size_t i = 0; i < count; ++i) {
    if (!validValue(i, candidate[i]))
      return false;
    if (candidate[i] == table[i].read())
      continue;
    sd |= table[i].storage == ParameterStorage::SD;
    ee |= table[i].storage == ParameterStorage::EEPROM;
  }
  // Update the complete group in RAM before scheduling the ordinary snapshot.
  applyCandidateParameters(true);
  markParameterWrites(sd, ee);
  write = ParameterStore::currentVersion(table[marker].storage);
  return true;
}

namespace {
void ParameterSession::reset() {
  txLength = txOffset = listIndex = 0;
  listing = false;
  sdNotice = eeNotice = StorageNotice::None;
}

void ParameterSession::prepareNext() {
  if (listing) {
    if (listIndex < count) {
      const auto &p = table[listIndex];
      char value[VALUE_SIZE], low[VALUE_SIZE], high[VALUE_SIZE];
      formatValue(listIndex, snapshot[listIndex], value, sizeof(value));
      formatValue(listIndex, p.minimum, low, sizeof(low));
      formatValue(listIndex, p.maximum, high, sizeof(high));
      bool readOnly = p.readOnly;
#if COFLY_BUILD_HIL
      if (listSimulation) readOnly = !listEditable || !Hil::editableInSession(p);
#endif
      queueReply(listId, "VALUE\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s", p.name, p.type(), value,
                 low, high, p.group, p.description,
                 p.storage == ParameterStorage::EEPROM ? "EEPROM" : "SD",
                 p.effect == ParameterEffect::Reboot ? "REBOOT" : "IMMEDIATE",
                 readOnly ? "READ_ONLY" : "EDITABLE");
      ++listIndex;
    } else {
      queueReply(listId, "END\t%u", static_cast<unsigned>(count));
      listing = false;
    }
    return;
  }
  if (sdNotice != StorageNotice::None || eeNotice != StorageNotice::None) {
    auto &notice = eeNotice != StorageNotice::None ? eeNotice : sdNotice;
    queueReply(0, "STORAGE\t%s\t%s", eeNotice != StorageNotice::None ? "EEPROM" : "SD",
               notice == StorageNotice::Saved ? "SAVED" : "FAILED");
    notice = StorageNotice::None;
    return;
  }
}

#if !COFLY_BUILD_HIL
// Only infrequent replies use the existing service's text formatter. Convert
// those fields to length-prefixed strings; periodic traffic never uses printf.
void ParameterSession::encodeReply(uint32_t id, int setIndex) {
  char fields[sizeof(txLine)];
  if (!txLength || txLength>=sizeof(fields)) return;
  memcpy(fields,txLine,txLength);
  fields[txLength-1] = 0;
  char *save = nullptr;
  strtok_r(fields,"\t",&save);
  strtok_r(nullptr,"\t",&save);
  const char *kind = strtok_r(nullptr,"\t",&save);
  if (!kind) { txLength = 0; return; }
  if (setIndex>=0 && !strcmp(kind,"OK")) {
    X6::Writer w(txLine,sizeof(txLine),X6::Ack,id);
    w.put16(setIndex);
    w.put32(transfer.bits(table[setIndex],table[setIndex].read()));
    w.byte(strstr(save,"\tSAVED") ? 1 : strstr(save,"\tRAM_ONLY") ? 2 : 0);
    txLength = w.finish();
    return;
  }
  X6::Writer w(txLine,sizeof(txLine),X6::Response,id);
  w.put32(transfer.schema);
  w.string(kind);
  while (char *field = strtok_r(nullptr,"\t",&save)) w.string(field);
  txLength = w.finish();
}

void ParameterSession::radioCommand(const uint8_t *raw) {
  const uint8_t type = raw[1];
  const unsigned n = X6::u16(raw+2);
  const uint32_t id = X6::u32(raw+4);
  const uint8_t *p = raw+8;
  if (type==X6::Read && (n==0 || n==4)) {
    transfer.capture(id,n==4 && X6::u32(p)==transfer.schema,snapshot);
    transfer.ready = storageReady;
    transfer.state = !ParameterSD::saveEnabled ? "RAM_ONLY" : parameterWritesPending() ? "PENDING" : loadState;
    transfer.matched = loadStats.matched;
    transfer.defaults = loadStats.defaultsUsed;
    transfer.skipped = loadStats.skipped;
    listIndex = 0;
    listing = true;
    txLength = transfer.frame(txLine,sizeof(txLine),0xfffe);
    return;
  }
  if (type==X6::Repeat && n==2 && id==transfer.request) {
    txLength = transfer.frame(txLine,sizeof(txLine),X6::u16(p));
    if (txLength) return;
  }
  if ((type==X6::Data || type==X6::Config) && !n) {
    txLength = x6GroundSample(type==X6::Config,true,id,txLine,sizeof(txLine));
    return;
  }
  char line[LINE_SIZE];
  int index = -1;
  if (type==X6::Set && n==10) {
    index = X6::u16(p+4);
    if (X6::u32(p)!=transfer.schema || index>=int(count)) {
      error(id,"SCHEMA","Refresh parameters before writing");
    } else {
      const auto &param = table[index];
      const uint32_t bits = X6::u32(p+6);
      float f;
      memcpy(&f,&bits,4);
      if (!param.integer && (bits & 0x7f800000u)==0x7f800000u) {
        error(id,"RANGE","Non-finite value");
      } else {
        char value[VALUE_SIZE];
        formatValue(index,param.integer ? double(int32_t(bits)) : double(f),value,sizeof(value));
        snprintf(line,sizeof(line),"PARAM SET %lu %s %s",(unsigned long)id,param.name,value);
        handleCommand(line);
      }
    }
  } else if (X6::command(type,id,p,n,line,sizeof(line))) {
    handleCommand(line);
  } else {
    error(id,"SYNTAX","Invalid command or expired snapshot");
  }
  encodeReply(id,index);
}

void ParameterSession::radioNext() {
  if (!listing) {
    if (sdNotice==StorageNotice::None && eeNotice==StorageNotice::None) return;
    const bool ee = eeNotice!=StorageNotice::None;
    auto &notice = ee ? eeNotice : sdNotice;
    X6::Writer w(txLine,sizeof(txLine),X6::Storage,0);
    w.byte(ee); w.byte(notice==StorageNotice::Saved);
    notice = StorageNotice::None;
    txLength = w.finish();
  } else if (listIndex<count) {
    txLength = transfer.frame(txLine,sizeof(txLine),listIndex);
    listIndex += transfer.cached ? X6::batchSize : 1;
    if (!txLength) {
      listing = false;
      error(transfer.request,"PARAM_SIZE","Parameter metadata too long");
      encodeReply(transfer.request);
    }
  } else {
    txLength = transfer.frame(txLine,sizeof(txLine),0xffff);
    listing = false;
  }
}

void ParameterSession::service(ParameterChannel &channel) {
  if (channel.replySize.load()) return; // Telemetry is still using txLine.
  txLength = txOffset = 0;
  const bool ready = channel.commandReady.load();
  const uint32_t current = channel.epoch.load();
  if (epoch != current) {
    reset();
    epoch = current;
  }
  if (deviceRebootPending()) return;
  const bool wasListing = listing;
  if (!listing && ready) {
    const uint32_t origin = channel.commandEpoch;
    if (!table || !count || count > MAX_PARAMETERS) {
      error(0, "REGISTRY_INVALID", "Parameter registry invalid");
      if (this==&radioSession) encodeReply(X6::u32(reinterpret_cast<uint8_t *>(channel.command)+4));
    } else if (this==&radioSession)
      radioCommand(reinterpret_cast<uint8_t *>(channel.command));
    else if (channel.overflow)
      error(0, "LINE_TOO_LONG", "Command exceeds 767 bytes");
    else
      handleCommand(channel.command);
    channel.commandReady.store(false);
    // 断开连接不撤销完整命令。旧请求的回执和参数列表不能交给新会话。
    if (origin != channel.epoch.load()) {
      reset();
      notifyTelemetryTask();
      return;
    }
  } else {
    if (!(current & 1u)) return;
    if (this==&radioSession) radioNext();
    else prepareNext();
  }
  if (txLength) {
    using Frame = ParameterChannel::ListFrame;
    channel.listFrame = wasListing ? (listing ? Frame::Value : Frame::End)
                                   : (listing ? Frame::Begin : Frame::None);
    channel.reply = txLine;
    channel.replyEpoch = current;
    channel.replySize.store(txLength);
    notifyTelemetryTask();
  }
}
#endif
} // namespace

#if !COFLY_BUILD_HIL
void pollParameterService() {
  collectStorageResults();
  servicePitchControllerSync();
#if COFLY_AIRCRAFT_COUNT == 3
  auto &sync = ParameterSync::local;
  auto &mail = ParameterSync::bus;
  if (sync.ready() && !parameterRebootRequired() && !deviceRebootPending()) {
    ParameterSync::Packet message;
    for (size_t n = 0; n < ParameterSync::capacity && mail.take(message); ++n) {
      sync.receive(message, [](size_t i, double value) {
        // Only actual value changes enter the normal validation and SD save path.
        if (saveOne(i, value, WriteSource::Can) == SaveResult::Rejected) return false;
        noteExplicitPitch(i);
        return true;
      });
    }
  }
#endif
  usbSession.service(usbParameters);
  radioSession.service(x6Parameters);
#if COFLY_AIRCRAFT_COUNT == 3
  if (!parameterRebootRequired() && !deviceRebootPending() && mail.produce()) notifyLinks();
#endif
  if (deviceRebootPending()) confirmRebootReplyQueued();
}
#endif

void discardDiagnosticOutput() {
  SharedStateGuard guard;
  diagnosticCount = 0;
}

bool takeDiagnosticOutput(char *text, size_t capacity, size_t &length) {
  SharedStateGuard guard;
  if (!diagnosticCount) return false;
  const auto &frame = diagnosticQueue[diagnosticRead];
  if (capacity < frame.length) return false;
  memcpy(text, frame.text, frame.length);
  length = frame.length;
  diagnosticRead = (diagnosticRead + 1) % diagnosticDepth;
  --diagnosticCount;
  return true;
}

bool queueUsbDiagnosticOutput(const char *text, size_t length) {
  if (!text || !length ||
      length >= UsbDiagnosticCapacity || text[length - 1] != '\n' || deviceRebootPending())
    return false;
  SharedStateGuard guard;
  if (diagnosticCount == diagnosticDepth) return false;
  auto &frame = diagnosticQueue[(diagnosticRead + diagnosticCount) % diagnosticDepth];
  memcpy(frame.text, text, length);
  frame.length = length;
  ++diagnosticCount;
#if !COFLY_BUILD_HIL
  notifyTelemetryTask();
#endif
  return true;
}

bool parameterMaintenanceBusy() { return maintenanceBusy.load(); }
LockedParameterMaintenance::LockedParameterMaintenance() {
  SharedStateGuard guard;
  acquired = isFlightLocked() && !maintenanceBusy.load();
  if (acquired) maintenanceBusy.store(true);
}
LockedParameterMaintenance::~LockedParameterMaintenance() {
  if (acquired) maintenanceBusy.store(false);
}

#if COFLY_BUILD_HIL
void setHilParameterSession(uint32_t session, bool healthy) {
  if (hilSessionId != session || !healthy) {
    if (edit.pending) {
      usbSession.error(edit.id, "UNCONFIRMED", "Simulation ended before acknowledgement");
      edit = {};
    }
    hilTuning = hilSaveFailed = false;
    hilSessionId = session;
  }
  hilConfiguration = !session;
}

bool hilUsbTuningAvailable() { return hilTuning && !hilSaveFailed; }

const uint8_t *hilUsbParameterExchange(bool poll, bool acknowledged, uint8_t result, bool saveFailed) {
  hilTuning = true;
  hilSaveFailed = saveFailed;
  if (acknowledged && edit.offered) {
    const auto &p = table[edit.index];
    if (result == 0 || result == 9)
      usbSession.queueReply(edit.id, "OK\t%s\t%s\t%s\t%s", p.name, p.type(), edit.value,
                            result == 0 ? "SAVED" : "RAM_ONLY");
    else
      usbSession.error(edit.id, result == 4 ? "RANGE" : result == 6 ? "INVALID_GROUP" :
                       result == 8 ? "PC_SAVE_FAILED" : "INVALID", p.name);
    edit = {};
  }
  if (!poll || !edit.pending || edit.offered) return nullptr;
  if (hilSaveFailed) {
    usbSession.error(edit.id, "READ_ONLY", "PC file unavailable");
    edit = {};
    return nullptr;
  }
  Hil::beginRamTuning();
  edit.offered = true;
  return reinterpret_cast<const uint8_t *>(edit.record);
}

bool hilParameterConfigurationAllowed() { return hilConfiguration; }
bool hilParameterServiceBusy() {
  return edit.pending || usbSession.txLength || usbSession.listing ||
    usbSession.sdNotice != StorageNotice::None || usbSession.eeNotice != StorageNotice::None;
}
bool hilParameterStartReady() {
  // READ is already a frozen snapshot. Do not fail HELLO during an auto-read.
  return hilConfiguration && table && count && !edit.pending &&
    !ParameterStore::dirty(ParameterStorage::SD) && !ParameterStore::dirty(ParameterStorage::EEPROM) && !rebootRequired;
}
bool submitHilParameterCommand(const char *line) {
  if (!line || strncmp(line, "PARAM", 5) || hilParameterServiceBusy()) return false;
  if (!table || !count) { usbSession.error(0,"REGISTRY_INVALID","Parameter registry invalid"); return true; }
  const size_t n = strlen(line);
  if (n >= LINE_SIZE) { usbSession.error(0,"LINE_TOO_LONG","Parameter command too long"); return true; }
  memcpy(usbSession.rxLine, line, n + 1);
  usbSession.handleCommand(usbSession.rxLine);
  return true;
}
void pollHilParameterService() {
  if (hilConfiguration) collectStorageResults();
  if (edit.pending && uint32_t(millis() - edit.started) > 5000) {
    usbSession.error(edit.id, "UNCONFIRMED", "No simulation acknowledgement");
    edit = {};
  }
  if (!USBSerial) {
    // Do not resume a half-sent table on a new connection.
    usbSession.txOffset = usbSession.txLength = 0;
    usbSession.listing = false;
    return;
  }
  if (!usbSession.txLength) {
    usbSession.prepareNext();
    return;
  }
  const int space = USBSerial.availableForWrite();
  if (space <= 0) return;
  size_t n = usbSession.txLength - usbSession.txOffset;
  if (n > 64) n = 64;
  if (n > size_t(space)) n = space;
  usbSession.txOffset += USBSerial.write(
      reinterpret_cast<const uint8_t *>(usbSession.txLine) + usbSession.txOffset, n);
  if (usbSession.txOffset == usbSession.txLength) usbSession.txLength = usbSession.txOffset = 0;
}
#endif
