// Host replay of both real protocol tasks, without opening any physical port.
// Include the session states here so a small synthetic registry can replace boot.
#include <string>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "system/frame_rx.h"
#include "tasks/scheduler.h"
#include "parameters/parameter_service.cpp"
#include "telemetry/telemetry.h"
#include "logger/flight_service_sample.h"
#include "logger/logger.h"
#include "storage/flight_storage.h"
#include "tasks/storage_queue.h"
#include "links/interaircraft_comm.h"

static bool telemetryReady;
#include "system/uart_rx.h"
extern "C" void coflyUsbPacket(const uint8_t *, unsigned);
void FrameRx::notifyAfterControl(FrameRx::Source source) { notifyFromISR(source); }
void FrameRx::notifyFromISR(FrameRx::Source source) {
  assert(source == Source::X6 || source == Source::Usb);
  telemetryReady = true;
}
void notifyTelemetryTask() { telemetryReady = true; }
static unsigned managerWakes;
static bool tryUnlock;
void notifyFlightModeManager() { ++managerWakes; }
void refreshRadioNormalization() {}
static bool paramReady, storageReadyEvent, onStorage, fileActive;
static bool failSD, failEEPROM, editDuringWrite;
static unsigned saves, eeSaves;
static double written;
static int writtenPitch = -1;
void notifyParameterTask() { paramReady = true; }
void wakeStorage() { storageReadyEvent = true; }
bool runStorageOperation(StorageOperation op, void *arg) {
  bool prior = onStorage;
  onStorage = true;
  bool result = op(arg);
  onStorage = prior;
  return result;
}
namespace ParameterSD {
int32_t saveEnabled = 0;
void initialize(bool, const FlightParameter *, size_t, const double *, ValueValidator) {}
bool load(double *, bool &, MigrationStats &) { return false; }
bool save(const double *values, bool) {
  assert(onStorage && !fileActive && !criticalDepth);
  ++saves;
  if (tryUnlock) {
    assert(parameterMaintenanceBusy());
    setFlightLocked(false);
    assert(isFlightLocked());
    tryUnlock = false;
  }
  written = values[12];
  const auto pitchIndex = findParameterIndex(table, count, "pitch_controller");
  if (pitchIndex < count) writtenPitch = int(values[pitchIndex]);
  if (editDuringWrite) {
    editDuringWrite = false;
    assert(saveParameterValue("value_10", 6));
    assert(values[12] == written);
  }
  return !failSD;
}
bool hasRecord(size_t) { return false; }
}
bool initializeEEPROMParameters(const FlightParameter *, size_t) { return false; }
bool readEEPROMParameter(const FlightParameter &, double &) { return false; }
bool hasEEPROMMigrationSource(const FlightParameter &) { return false; }
bool saveEEPROMParameters(const double *, bool) {
  assert(onStorage && !criticalDepth);
  ++eeSaves;
  return !failEEPROM;
}
const char *eepromParameterState() { return "TEST"; }
const FlightParameter *flightParameterTable(size_t &) { return nullptr; }
bool imuCalibrationValid() { return true; }
void loadImuCalibration() {}
bool deviceRebootPending() { return false; }
bool requestDeviceReboot() { return false; }
void pollDeviceReboot(bool) {}
void confirmRebootReplyQueued() {}
void pollSdFileService(bool) {}
bool sdFileSessionActive() { return fileActive; }
static unsigned fileCommands;
void handleSdFileCommand(char *, char *out, size_t n) {
  ++fileCommands;
  assert(onStorage);
  snprintf(out, n, "@COFLY\t32\tSD_KEEP\n");
}
static float angleReading;
void requestLockedOutput() {}
bool readRotateCalibrationSample(float &value) { value = angleReading; return true; }
bool readImuCalibrationSample(float *values) { values[2] = 1.125f; return true; }
bool readAirspeedCalibrationSample(float &) { return false; }
void applyAirspeedCalibration(float) {}
RadioChannelParameters radioChannelParameters[8];
static bool haveTuning;
static float knobs[4];
bool readTuningChannel(unsigned ch, float &input) {
  input = knobs[ch - 5];
  return haveTuning;
}
uint32_t sbusLostFrameCount() { return 0; }
AuxiliarySampleTimes lastAuxiliarySampleTimes() { return {}; }
AuxiliarySensorPresence detectedAuxiliarySensors() { return {true, true}; }
ImuPipelineStats imuPipelineStats() { return {}; }
LinkReceiveTimes lastLinkReceiveTimes() { return {}; }
// This host fixture has no SD log writer or pending log error.
uint16_t failedLogNumber() { return 0; }

void copyFlightServiceSample(FlightServiceSample &out) {
  out = {};
  out.sampledMs = millis();
  out.radioValid = out.locked = out.leftFresh = out.rightFresh = true;
  for (int &v : out.radioRaw) v = 1500;
}

static void inject(Stream &port, const std::string &line) {
  if (&port == &Serial)
    coflyUsbPacket(reinterpret_cast<const uint8_t *>(line.data()), line.size());
  else
    UartRx::inject(FrameRx::Source::X6, reinterpret_cast<const uint8_t *>(line.data()), line.size());
}

static void runStorage() {
  storageReadyEvent = false;
  onStorage = true;
  serviceStorageFiles();
  ParameterStore::service();
  onStorage = false;
}

static void checkStorage() {
  using namespace ParameterStore;
  const auto sd = ParameterStorage::SD;
  const auto ee = ParameterStorage::EEPROM;
  assert(dirty(sd) && nextDelayMs() == UINT32_MAX && !saves);
  ParameterSD::saveEnabled = 1;
  assert(saveParameterValue("value_10", 3));
  nowUs += 1900000;
  assert(saveParameterValue("value_10", 4));
  nowUs += 1999000;
  runStorage();
  assert(nextDelayMs() == 1 && !saves);
  nowUs += 1000;
  const auto inFlight = currentVersion(sd);
  editDuringWrite = true;
  runStorage();
  assert(saved(inFlight) && !saved(currentVersion(sd)));
  assert(saves == 1 && written == 4 && dirty(sd) && takeResult(sd) == Result::None);
  assert(nextDelayMs() == 2000);
  nowUs += 2000000;
  failSD = true;
  runStorage();
  assert(saves == 2 && written == 6 && dirty(sd) && takeResult(sd) == Result::Failed);
  assert(nextDelayMs() == 2000);
  changed(ee);
  fileActive = true;
  nowUs += 2000000;
  runStorage();
  assert(eeSaves == 1 && takeResult(ee) == Result::Saved && saves == 2);
  assert(nextDelayMs() == UINT32_MAX && !flushParameterWrites());
  fileActive = failSD = false;
  runStorage();
  assert(saves == 3 && takeResult(sd) == Result::Saved && !dirty(sd));
  assert(saveParameterValue("value_10", 7));
  failSD = true;
  assert(!flushParameterWrites() && dirty(sd));
  failSD = false;
  assert(flushParameterWrites() && written == 7 && !dirty(sd));

  // A verified replacement is private until the caller commits it to RAM.
  assert(saveParameterValue("value_10", 8));
  std::vector<double> replacement(count);
  for (size_t i = 0; i < count; ++i) replacement[i] = table[i].read();
  replacement[12] = 9;
  const unsigned before = saves;
  fileActive = true;
  assert(!commitSD(replacement.data()) && dirty(sd) && saves == before);
  fileActive = false;
  failSD = true;
  assert(!commitSD(replacement.data()) && dirty(sd) && table[12].read() == 8);
  failSD = false;
  assert(commitSD(replacement.data()) && !dirty(sd) && written == 9);
  assert(table[12].read() == 8 && takeResult(sd) == Result::None);
  assert(nextDelayMs() == UINT32_MAX);
}

static void checkCalibrationStorage(std::vector<FlightParameter> &registry) {
  using namespace ParameterStore;
  constexpr auto ee = ParameterStorage::EEPROM, sd = ParameterStorage::SD;
  static float offset = 0;
  registry.emplace_back("mt6701_zero", &offset, 0, 359.99999, "Test", "Angle", ee);
  static float biases[IMU_CALIBRATION_OFFSET_COUNT];
  static int32_t valid, model, checksum;
  const char *names[] = {"ax", "ay", "az", "gx", "gy", "gz"};
  for (unsigned i = 0; i < IMU_CALIBRATION_OFFSET_COUNT; ++i) {
    indices.imuOffsets[i] = registry.size();
    registry.emplace_back(names[i], &biases[i], -10, 10, "Test", "Bias", ee);
  }
  indices.imuValid = registry.size();
  registry.emplace_back("imu_calibration_valid", &valid, 0, 1, "Test", "Valid", ee);
  indices.imuModel = registry.size();
  registry.emplace_back("imu_calibration_model", &model, 0, 10, "Test", "Model", ee);
  indices.imuChecksum = registry.size();
  registry.emplace_back("imu_calibration_crc", &checksum, INT32_MIN, INT32_MAX, "Test", "CRC", ee);
  table = registry.data();
  count = registry.size();
  ParameterStore::initialize(table, count);
  auto calibrate = [](float degrees) {
    angleReading = degrees;
    assert(!startSensorCalibration("ROTATE"));
    acknowledgeCalibrationLock();
    pollRotateCalibration();
    serviceCalibrationParameters();
    assert(offset == degrees && !strcmp(sensorCalibrationSnapshot().status, "APPLIED"));
  };
  auto status = [] { return sensorCalibrationSnapshot().storage; };

  // A failed SD edit must not drag a successful EEPROM calibration into PENDING.
  failSD = true;
  assert(saveParameterValue("value_10", 9));
  calibrate(42);
  assert(!strcmp(status(), "PENDING"));
  nowUs += 2000000;
  runStorage();
  assert(takeResult(ee) == Result::Saved && takeResult(sd) == Result::Failed);
  assert(parameterWritesPending() && !dirty(ee) && !strcmp(status(), "SAVED"));
  assert(!flushParameterWrites()); // whole-device reboot barrier still checks SD

  // A failed EEPROM write stays pending even after SD recovers. A newer
  // coalesced snapshot covers the calibration, even if another edit follows.
  failSD = false;
  failEEPROM = true;
  calibrate(43);
  const auto target = currentVersion(ee);
  nowUs += 2000000;
  runStorage();
  assert(!dirty(sd) && dirty(ee) && !saved(target) && !strcmp(status(), "PENDING"));
  failEEPROM = false;
  changed(ee);
  nowUs += 2000000;
  runStorage();
  changed(ee);
  assert(saved(target) && !saved(currentVersion(ee)) && !strcmp(status(), "SAVED"));
  assert(flushParameterWrites() && !parameterWritesPending());
  const auto writes = eeSaves;
  calibrate(43);
  assert(!strcmp(status(), "SAVED") && !dirty(ee) && eeSaves == writes);
  // The entire IMU group also uses its own medium and one verified revision.
  failSD = true;
  assert(saveParameterValue("value_10", 5));
  assert(!startSensorCalibration("IMU"));
  acknowledgeCalibrationLock();
  for (unsigned i = 0; i < 1500; ++i) pollImuCalibration();
  serviceCalibrationParameters();
  assert(valid && biases[2] == 0.125f && checksum == imuCalibrationFingerprint(biases, model));
  assert(!strcmp(status(), "PENDING"));
  nowUs += 2000000;
  runStorage();
  assert(dirty(sd) && !dirty(ee) && !strcmp(status(), "SAVED"));
  std::fputs("OK calibration storage: IMU and rotate, independent media, retry, coalesced versions, unchanged value, reboot barrier\n", stderr);
}

static void checkModeManager(std::vector<FlightParameter> &registry) {
  using namespace ControlParameters;
  registry.emplace_back("flight_mode", &flight_mode, 0, 1, "Control", "Mode");
  registry.emplace_back("brake_enabled", &brake_enabled, 0, 1, "Control", "Brake");
  registry.emplace_back("Kp_pitch_angle", &Kp_pitch_angle, 0, 10, "Attitude", "P");
  registry.emplace_back("maxRoll", &maxRoll, 0, 180, "Control", "Max roll");
  static char names[4][4][18];
  for (unsigned i = 0; i < 4; ++i) {
    auto &b = RadioTuning::bindings[i];
    for (unsigned j = 0; j < 4; ++j) {
      indices.radioTuning[i][j] = registry.size();
      snprintf(names[i][j], sizeof(names[i][j]), "map%u_%u", i, j);
      if (j == 0 || j == 3)
        registry.emplace_back(names[i][j], j == 0 ? &b.key : &b.levels, 0, INT32_MAX, "RC tuning", "Map");
      else
        registry.emplace_back(names[i][j], j == 1 ? &b.low : &b.high, -10, 10, "RC tuning", "Map");
    }
  }
  table = registry.data();
  count = registry.size();
  ParameterStore::initialize(table, count);
  storageReady = true;
  ParameterSD::saveEnabled = 1;
  auto bind = [](const char *expected) {
    char line[] = "GCS RC_MAP 42 flight_mode 0 1 brake_enabled 0 1 OFF 0 0 OFF 0 0 0 0 0 0";
    char response[768]{};
    handleGroundStationCommand(line, response, sizeof(response));
    assert(strstr(response, expected) && !parameterMaintenanceBusy());
  };
  haveTuning = true;
  knobs[0] = 1;
  knobs[1] = -1;
  managerWakes = 0;
  assert(!requestRadioTuning()); // no assigned input yet
  setFlightLocked(false);
  assert(!isFlightLocked());
  bind("LOCK_REQUIRED");
  setFlightLocked(true);
  failSD = tryUnlock = true;
  bind("SAVE_FAILED");
  assert(!tryUnlock && !RadioTuning::bindings[0].key && !managerWakes);
  failSD = false;
  tryUnlock = true;
  bind("SAVED");
  assert(!tryUnlock && isFlightLocked() && managerWakes == 1);
  assert(flight_mode == 1 && brake_enabled == 0 && !requestRadioTuning());
  setFlightLocked(false);
  assert(!isFlightLocked());
  // Bindings remain usable after unlock. Both switches change in the same frame.
  auto version = [] { return ParameterStore::currentVersion(ParameterStorage::SD).revision; };
  const auto before = version();
  knobs[0] = -1;
  knobs[1] = 1;
  paramReady = false;
  assert(requestRadioTuning() && paramReady);
  paramReady = false;
  assert(requestRadioTuning() && !paramReady && flight_mode == 1 && brake_enabled == 0);
  serviceRadioTuning(true);
  assert(flight_mode == 0 && brake_enabled == 1 && !requestRadioTuning());
  assert(version() == before + 1 && managerWakes == 2);
  // Knob jitter within a switch position still releases the pending sticks.
  knobs[0] = -.99f;
  assert(requestRadioTuning());
  serviceRadioTuning(true);
  assert(!requestRadioTuning() && version() == before + 1 && managerWakes == 3);
  knobs[0] = 1;
  assert(requestRadioTuning());
  knobs[0] = -1; // a newer sample overtakes the request
  serviceRadioTuning(true);
  assert(!requestRadioTuning() && flight_mode == 0 && managerWakes == 4);
  assert(saveParameterValue("Kp_pitch_angle", 4) && managerWakes == 4);
  assert(saveParameterValue("maxRoll", 42) && managerWakes == 5);
  assert(saveParameterValue("maxRoll", 42) && managerWakes == 5);
  setFlightLocked(true);
  assert(!criticalDepth);
  fprintf(stderr, "OK RC_MAP lock through SD success/failure, atomic tuning, Flight Mode Manager notifications\n");
}

static void checkPitchSync(std::vector<FlightParameter> &registry) {
  using namespace ControlParameters;
  constexpr auto sd = ParameterStorage::SD;
  registry.emplace_back("pitch_controller", &pitch_controller, 0, 1, "Control", "Pitch", sd);
  registry.emplace_back("roll_controller", &roll_controller, 0, 1, "Control", "Roll", sd);
  table = registry.data();
  count = registry.size();
  ParameterStore::initialize(table, count);
  ParameterSD::saveEnabled = 1;
  pitch_controller = 0;
  roll_controller = 1;
  setFlightLocked(false);
  assert(!isFlightLocked());
  const unsigned before = saves;
  paramReady = false;
  aircraftIdParameter = 1;
  activateAircraftConfiguration();
  requestPitchControllerSync(1);
  assert(!paramReady);
  aircraftIdParameter = 2;
  activateAircraftConfiguration();
  requestPitchControllerSync(2);
  requestPitchControllerSync(0);
  assert(!paramReady && !ParameterStore::dirty(sd));
  // 两个相反的指令都在 Parameters 得到调度之前到达。
  requestPitchControllerSync(1);
  requestPitchControllerSync(0);
  assert(paramReady);
  pollParameterService();
  assert(!pitch_controller && !ParameterStore::dirty(sd));
  for (int target : {1, 0}) {
    paramReady = false;
    requestPitchControllerSync(target);
    assert(paramReady && pitch_controller != target);
    paramReady = false;
    requestPitchControllerSync(target);
    assert(!paramReady);
    pollParameterService();
    assert(pitch_controller == target && roll_controller == 1 && ParameterStore::dirty(sd));
    const auto version = ParameterStore::currentVersion(sd);
    const auto prior = saves;
    paramReady = false;
    for (int i = 0; i < 1000; ++i) {
      nowUs += 2000;
      requestPitchControllerSync(target);
      assert(!paramReady && saves == prior);
      runStorage();
    }
    assert(writtenPitch == target && saves == prior + 1 && ParameterStore::saved(version));
    assert(!ParameterStore::dirty(sd) && !ParameterStore::dirty(ParameterStorage::EEPROM));
  }
  assert(saves == before + 2 && !criticalDepth);
  fprintf(stderr, "OK pitch sync: unlocked PID/INDI, newest request, 500 Hz repeats and delayed SD snapshots\n");
}

static void checkUsbReconnect(float &gain) {
  auto session = [](bool open) {
    Serial.connected = open;
    FrameRx::usbSession(open);
  };
  uint32_t nextTelemetry = millis();
  auto pump = [&](unsigned cycles) {
    for (unsigned i = 0; i < cycles; ++i) {
      nowUs += 1000;
      if (telemetryReady || millis() >= nextTelemetry) {
        telemetryReady = false;
        telemetry();
        const uint32_t delay = telemetryDelayMs(millis());
        nextTelemetry = delay == UINT32_MAX ? UINT32_MAX : millis() + delay;
      }
      if (paramReady) {
        paramReady = false;
        pollParameterService();
      }
      if (storageReadyEvent) runStorage();
    }
  };
  Serial.freeBytes = 2048;
  telemetryReady = true;
  pump(30);
  Serial.tx.clear();
  const unsigned filesBefore = fileCommands;
  // Park four consecutive commands in the mailbox, the retained line, the
  // completed line queue and the packet ring. Disconnect before Parameters runs.
  inject(Serial, "PARAM SET 71 value_10 1\nPARAM SET 72 value_10 2\nPARAM SET 73 value_10 3\n");
  telemetry();
  telemetry();
  assert(usbParameters.commandReady && FrameRx::hasLine(true));
  inject(Serial, "PARAM SET 74 value_10 4\nSD KEEP 75\nPARAM READ 76\nPARAM SET 77 value_10 ");
  session(false);
  std::vector<int> observed;
  for (int i = 0; i < 30; ++i) {
    const float old = gain;
    pump(1);
    if (gain != old) observed.push_back(int(gain));
  }
  assert((observed == std::vector<int>{1, 2, 3, 4}));
  assert(!usbSession.listing && !usbParameters.commandReady && fileCommands == filesBefore + 1);
  session(true);
  inject(Serial, "9\n");
  pump(30);
  assert(gain == 4 && !usbSession.listing); // the preceding partial SET stayed behind

  // Both scheduling orders, including multiple session changes within one tick.
  for (bool parametersFirst : {false, true}) {
    inject(Serial, parametersFirst ? "PARAM SET 78 value_10 6\n" : "PARAM SET 79 value_10 5\n");
    telemetry();
    assert(usbParameters.commandReady);
    session(false);
    session(true);
    session(false);
    session(true);
    if (parametersFirst) pollParameterService();
    pump(40);
    assert(gain == (parametersFirst ? 6 : 5));
  }
  const std::string replies(Serial.tx.begin(), Serial.tx.end());
  assert(replies.find("@COFLY\t7") == std::string::npos && replies.find("\tSD_KEEP") == std::string::npos);
  assert(replies.find("\tVALUE\t") == std::string::npos && replies.find("\tBEGIN\t") == std::string::npos);
  // A new client can reuse a previous request ID and receives only its own reply.
  inject(Serial, "PARAM SET 78 value_10 7\n");
  pump(40);
  assert(gain == 7);
  assert(std::string(Serial.tx.begin(), Serial.tx.end()).find("@COFLY\t78\tOK\tvalue_10\tfloat\t7") != std::string::npos);
  fprintf(stderr, "OK USB reconnect: retain complete commands at all RX stages, discard fragments and isolate old replies\n");
}

static std::string request(X6::Type kind, uint32_t id, uint32_t value = 0) {
  char buf[64];
  X6::Writer w(buf, sizeof(buf), kind, id);
  if (kind == X6::Ping) w.byte(value);
  if (kind == X6::Set) {
    w.put32(transfer.schema);
    w.put16(12);  // value_10 follows aircraft_id, trim and ten other values.
    w.real(float(value));
  }
  return std::string(buf, w.finish());
}

int main() {
#ifdef _WIN32
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  aircraftIdParameter = 1;
  activateAircraftConfiguration();
  static int32_t pwm = 1500;
  static float gains[120];
  static char names[120][16];
  std::vector<FlightParameter> registry;
  registry.emplace_back("aircraft_id", &aircraftIdParameter, 0, 3, "Test", "ID");
  registry.emplace_back("trim", &pwm, 1000, 2000, "Test", "Trim");
  for (unsigned i = 0; i < 120; ++i) {
    snprintf(names[i], sizeof(names[i]), "value_%u", i);
    gains[i] = 1;
    registry.emplace_back(names[i], &gains[i], 0, 10, "Test", "Test of interleaving parameter list and live frames");
  }
  table = registry.data();
  count = registry.size();
  ParameterStore::initialize(table, count);
  loadStats.defaultsUsed = count;
  for (auto &a : indices.actuators) a = {1, 1, 1, 1};
  RadioTuning::publishStatus();
  transfer.initialize(table, count);
  beginTelemetryLink();
  FrameRx::enableNotifications();
  FrameRx::usbSession(true);
  telemetryReady = false;
  const auto caps = request(X6::Caps, 1);
  const auto expired = request(X6::Set, 55, 8);
  inject(Serial8, caps.substr(0, 4));
  assert(telemetryReady && !FrameRx::hasLine(false));
  telemetryReady = false;
  inject(Serial, "GCS CA");
  assert(telemetryReady && !FrameRx::hasLine(true));
  unsigned telemetryDue = 0;
  Serial8.buffered = true;
  Serial8.freeBytes = 1087;
  Serial.freeBytes = 17; // split even the shortest reply
  for (unsigned t = 0; t < 25000; ++t) {
    nowUs = t * 1000;
    if (t == 1) inject(Serial8, caps.substr(4) + request(X6::Read, 2));
    if (t == 40) inject(Serial, "PS 30\nSD KEEP 32\n");
    if (t == 750) inject(Serial8, request(X6::Ping, 3));
    if (t == 1250) inject(Serial8, request(X6::Ping, 4, 1));
    if (t == 1550) inject(Serial, "GCS DATA 31\n");
    if (t == 2500) inject(Serial, "GCS TIMES 33\n");
    if (t == 6000) inject(Serial, "GCS PING 56 0\n");
    if (t == 14100) inject(Serial8, request(X6::Set, 5, 2));
    if (t == 14500) inject(Serial8, request(X6::Repeat, 77));
    if (t == 14600) inject(Serial8, request(X6::Config, 6));
    if (t == 14700) inject(Serial8, std::string(800, 'x') + '\0' + request(X6::Caps, 7));
    if (t == 15000) inject(Serial, "PARAM SET 54 value_10 ");
    if (t == 15005) { Serial.connected = false; FrameRx::usbSession(false); }
    if (t == 15020) { Serial.connected = true; FrameRx::usbSession(true); inject(Serial, "7\n"); }
    if (t == 15300) inject(Serial8, expired.substr(0, 6));
    if (t == 17500) inject(Serial8, expired.substr(6));
    if (t == 17900) inject(Serial8, request(X6::Caps, 8));
    if (t == 18400) inject(Serial8, request(X6::Times, 9));
    // Drain at the configured 8N1 baud and force a stall longer than a stream period.
    auto drained = [](uint64_t ms) { return ms * TELEMETRY_BAUD / 10000; };
    if (t >= 16000 && t < 17700) Serial8.freeBytes = 0;
    else Serial8.freeBytes = std::min(1087, Serial8.freeBytes + int(drained(t+1) - drained(t)));
    if (telemetryReady || t >= telemetryDue) {
      telemetryReady = false;
      telemetry();
      telemetryDue = t + telemetryDelayMs(t);
    }
    // No parameter wakeups for the normal stream or a UART stall.
    if (t >= 16000 && t < 17400) assert(!paramReady);
    if (paramReady && (t < 3000 || t >= 3600)) {
      paramReady = false;
      pollParameterService();
    }
    if (storageReadyEvent || ParameterStore::nextDelayMs() == 0) runStorage();
    if (t == 20) assert(lastGroundContact().ageMs == UINT32_MAX);
    if (t == 500) assert(lastGroundContact().sd && lastGroundContact().ageMs < 500);
    if (t == 900) assert(!lastGroundContact().sd && lastGroundContact().ageMs <= 150);
    if (t == 5500) assert(!lastGroundContact().online());
    if (t == 6100) assert(!lastGroundContact().sd && lastGroundContact().ageMs <= 100);
  }
  assert(gains[10] == 2 && !criticalDepth);
  checkStorage();
  checkCalibrationStorage(registry);
  checkModeManager(registry);
  const std::string usb(Serial.tx.begin(), Serial.tx.end());
  assert(usb.find("@COFLY\t30\tCAPS") != std::string::npos);
  assert(usb.find("@COFLY\t32\tSD_KEEP\n") != std::string::npos);
  assert(usb.find("@COFLY\t31\tDATA") != std::string::npos);
#if USE_GPS_M8N
  assert(usb.find("gps=M8N\tgps_module=CUAV_NEO_V2\n") != std::string::npos);
  assert(usb.find("@COFLY\t33\tTIMES") != std::string::npos && usb.find("gps_online=0") != std::string::npos);
#endif
  assert(usb.find("@COFLY\t2\tVALUE") == std::string::npos);
  auto end = Serial8.tx.size();
  while (end && Serial8.tx[end-1] != 0) --end;
  checkUsbReconnect(gains[10]);
  checkPitchSync(registry);
  std::fwrite(Serial8.tx.data(), 1, end, stdout);
}
