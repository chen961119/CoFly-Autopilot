// Sequential replay of the real calibration jobs. Replace only peripherals and task notifications.
#include <Arduino.h>
#include <FreeRTOS.h>
#include <cstdio>
#include <Adafruit_SSD1306.h>
#include "config/serial_config.h"
#include "hmi/human_interface.h"
#include "hmi/status_menu.h"
#include "gps/gps.h"
#include "links/interaircraft_comm.h"
#include "telemetry/telemetry.h"
#include "logger/logger.h"
#include "radio/radio_comm.h"
#include "parameters/parameter_service.h"
#include "storage/parameter_storage.h"
#include "imu/imu_sampling.h"
#include "sensors/sensor_calibration.h"
#include "sensors/sensor_processing.h"
#include "system/device_reboot.h"
#include "system/flight_lock.h"
#include "tasks/scheduler.h"

namespace {
unsigned locks, notifications, imuReads, angleReads, pressureReads, zeros, saves;
bool maintenance = false;
unsigned lockRequests = 0;
bool locked, reboot, pending, validAngle = true, validImu = true, fresh = true;
AuxiliarySensorPresence sensors{};
bool gyroOnline = true, accelOnline = true, airOnline = true, airBad = false;
RadioInputStatus receiver = RadioInputStatus::Valid;
GroundContact station{37, false};
LoggerStatus card = LoggerStatus::NoCard;
CanDisplayStatus can{2, UINT32_MAX};
int node = 1;
} // namespace
unsigned long current_time = 0;
float att[3]{}, relativeAngle_ready = 0;
int aircraftId() { return node; }
bool aircraftConfigurationValid() { return true; }
bool imuCalibrationValid() { return saves != 0; }
bool rotateSensorValid() { return validAngle; }
ImuPipelineStats imuPipelineStats() {
  ImuPipelineStats t{};
  if (validImu && gyroOnline) t.gyroMs = millis();
  if (validImu && accelOnline) t.accelMs = millis();
  return t;
}
int radio_channel1_raw = 1500;
bool radioInputValid() { return true; }
RadioInputStatus radioInputStatus() { return receiver; }
uint32_t radioExpiryDelayMs() { return 240; }
GroundContact lastGroundContact() { return station; }
CanDisplayStatus canDisplayStatus() { return can; }
float airspeed = 12.4f;
AirspeedDiagnostics airspeedDiagnostics() { return {}; }
AuxiliarySampleTimes lastAuxiliarySampleTimes() {
  if (!airOnline) return {};
  return {millis(), millis(), millis(), airBad ? 0u : millis(), true, 0};
}
#if USE_GPS_M8N
Gps::Sample gpsSample{};
Gps::Sample Gps::read(Gps::Diagnostics *) { return gpsSample; }
#endif
uint32_t loggerCardMiB() { return 0; }
uint32_t flightLogWriteFailures() { return 0; }
AuxiliarySensorPresence detectedAuxiliarySensors() { return sensors; }
LoggerStatus loggerStatus() { return card; }
unsigned loggerFileNumber() { return 27; }
bool isFlightLocked() { return locked; }
void setFlightLocked(bool value) {
  ++lockRequests;
  locked = value || maintenance;
}
bool deviceRebootPending() { return reboot; }
bool parameterRebootRequired() { return false; }
bool parameterMaintenanceBusy() { return maintenance; }
bool ParameterStore::saved(WriteVersion target) {
  assert(target.medium == ParameterStorage::EEPROM && target.revision == saves);
  return !pending;
}
void requestLockedOutput() { ++locks; }
void notifyParameterTask() { ++notifications; }
bool queueUsbDiagnosticOutput(const char *, size_t) { return true; }

bool readImuCalibrationSample(float values[6]) {
  assert(!criticalDepth);
  ++imuReads;
  values[2] = 1.25f;
  return validImu;
}
bool readRotateCalibrationSample(float &value) {
  assert(!criticalDepth);
  ++angleReads;
  value = 359.5f;
  return validAngle;
}
bool readAirspeedCalibrationSample(float &pressure) {
  assert(!criticalDepth);
  ++pressureReads;
  pressure = 0.125f;
  return fresh;
}
void applyAirspeedCalibration(float value) {
  assert(!criticalDepth && value == 0.125f);
  ++zeros;
}
bool saveRotateCalibrationParameter(float value, ParameterStore::WriteVersion &write) {
  assert(!criticalDepth && value == 359.5);
  write = {ParameterStorage::EEPROM, ++saves};
  pending = true;
  return true;
}
bool saveImuCalibrationParameters(const float *values, ParameterStore::WriteVersion &write) {
  assert(!criticalDepth && values[2] == 0.25f && values[5] == 0.0f);
  write = {ParameterStorage::EEPROM, ++saves};
  pending = true;
  return true;
}

static void panelTicks(unsigned ms) {
  for (unsigned i = 0; i < ms; i += 2) {
    servicePanel();
    assert(!criticalDepth && Wire1.clock == 100000);
    nowUs += 2000;
  }
}

using Oled::Layout;
using Oled::Page;
static void press(unsigned pin, unsigned duration = 80) {
  levels[pin] = LOW;
  panelTicks(duration);
  levels[pin] = HIGH;
  panelTicks(160); // One full 128x64 frame may take 64 two-millisecond slices.
}
static void next(unsigned count = 1) {
  while (count--) press(BoardPins::menuLeft);
}
static void back() { press(BoardPins::menuLeft, 720); }
static void enter() { press(BoardPins::menuRight); }

static Oled::View verify(Page page, Layout layout = Layout::Detail) {
  const auto v = Oled::currentView(millis());
  assert(v.page == page && v.layout == layout);
  uint8_t expected[SCREEN_BYTES];
  static_assert(SCREEN_BYTES == sizeof(Wire1.screen) && SCREEN_BYTES == 1024);
  Oled::draw(v, expected);
  assert(!memcmp(expected, Wire1.screen, sizeof(expected)));
  return v;
}

static void checkBootLogo() {
  assert(columnsReversed && rowsReversed);
  const auto dot = [](int x, int y) { return (Wire1.screen[128 * (y / 8) + x] >> (y % 8)) & 1; };
  unsigned lit = 0;
  for (int y = 0; y < 64; y += 2)
    for (int x = 0; x < 128; ++x) {
      assert(dot(x, y) == dot(x, y + 1));
      lit += 2 * dot(x, y);
    }
  assert(lit == 2206 && dot(64, 6) && !dot(64, 5) && !dot(35, 6));
  assert(dot(35, 28) && dot(97, 28) && dot(64, 55) && !dot(64, 56));
  puts("OK original thumb: 32 row pairs, 2206 lit pixels, front-facing orientation");
}

static void checkDeviceStates() {
  auto home = []() {
    Oled::View v{};
    Oled::statusPage(v);
    return v;
  };
  can.fresh = 0;
  gyroOnline = accelOnline = airOnline = false;
  receiver = RadioInputStatus::Missing;
  station = {UINT32_MAX, false};
  const auto empty = home();
  for (const auto &value : empty.fields) assert(!strcmp(value, "--"));
  assert(!strcmp(empty.log, "--"));
  can.fresh = 1;
  gyroOnline = airOnline = airBad = true;
  receiver = RadioInputStatus::Failsafe;
  station = {100, false, true};
  card = LoggerStatus::Error;
#if USE_GPS_M8N
  gpsSample.online = true;
#endif
  const auto bad = home();
  for (unsigned i = 0; i < 6; i++) assert(!strcmp(bad.fields[i], i == 4 && !USE_GPS_M8N ? "--" : "NO"));
  assert(!strcmp(bad.log, "NO"));
  can.fresh = 2;
  accelOnline = true;
  airBad = false;
  receiver = RadioInputStatus::Valid;
  station = {100, false};
  card = LoggerStatus::Recording;
#if USE_GPS_M8N
  gpsSample.valid = true;
#endif
  const auto healthy = home();
  for (unsigned i = 0; i < 6; i++)
    assert(!strcmp(healthy.fields[i], i == 4 && !USE_GPS_M8N ? "--" : "OK"));
  assert(!strcmp(healthy.log, "#027"));
  node = 2;
  assert(!strcmp(home().fields[0], "--") && !strcmp(home().fields[2], "--"));
  can.invalid = true;
  assert(!strcmp(home().fields[0], "NO"));
  can.invalid = false;
  can.commandAgeMs = 20;
  assert(!strcmp(home().fields[0], "OK"));
  can.commandAgeMs = 1001;
  assert(!strcmp(home().fields[0], "--"));
  node = 1;
  receiver = RadioInputStatus::Timeout;
  station = {3001, false};
#if USE_GPS_M8N
  gpsSample.online = gpsSample.valid = false;
  gpsSample.receivedMs = millis();
#endif
  const auto disconnected = home();
  for (const auto i : {2, 4, 5}) assert(!strcmp(disconnected.fields[i], "--"));
  receiver = RadioInputStatus::Valid;
  station = {37, false};
  puts("OK device overview: disconnected --, fault NO, healthy OK, SD file number");
}

static void checkCalibration() {
  assert(!strcmp(startSensorCalibration("ROTATE"), "LOCK_REQUIRED"));
  locked = true;
  assert(!strcmp(startSensorCalibration("ROTATE"), "SENSOR_NOT_CONNECTED"));
  assert(!strcmp(startSensorCalibration("AIRSPEED"), "SENSOR_NOT_CONNECTED"));
  assert(!sensorCalibrationBusy() && !locks && !angleReads && !pressureReads);
  sensors = {true, true};
  initializeHumanInterface();
  checkBootLogo();
  // Startup initializes the display and buttons. Only HMI configures or drives LEDs.
  assert(!pinModes[32] && !pinModes[33] && !pinWrites[32] && !pinWrites[33]);
  initializeFlightModeIndicators();
  assert(pinModes[32] == OUTPUT && pinModes[33] == OUTPUT);
  assert(levels[32] == HIGH && levels[33] == HIGH);
  for (unsigned i = 0; i < 500; ++i) displayFlightModeIndicators(MANUAL_MODE);
  assert(levels[33] == HIGH && levels[32] == LOW);
  assert(pinWrites[33] == 1 && pinWrites[32] == 2);
  for (unsigned i = 0; i < 500; ++i) displayFlightModeIndicators(STABILIZE_MODE);
  assert(levels[33] == HIGH && levels[32] == HIGH);
  assert(pinWrites[33] == 1 && pinWrites[32] == 3);
  assert(BoardPins::menuLeft == BoardPins::imuButton && BoardPins::menuRight == BoardPins::modeButton);
  levels[BoardPins::menuRight] = LOW;
  panelTicks(1300);
  assert(Wire1.pagesSeen == 0xff);
  levels[BoardPins::menuRight] = HIGH;
  panelTicks(100);
  verify(Page::Home, Layout::Alert);
  assert(!sensorCalibrationBusy() && locked);
  levels[BoardPins::menuRight] = levels[BoardPins::menuLeft] = LOW;
  panelTicks(800);
  levels[BoardPins::menuRight] = levels[BoardPins::menuLeft] = HIGH;
  panelTicks(100);
  press(BoardPins::menuRight, 1200);
  assert(!sensorCalibrationBusy() && locked);
  enter(); // Calibration required. Enter IMU CAL but never start without confirmation.
  assert(verify(Page::Imu).selected == 5);
  enter();
  assert(!verify(Page::Imu, Layout::Confirm).yes);
  enter();
  assert(!sensorCalibrationBusy());
  enter();
  next();
  enter();
  verify(Page::Imu, Layout::Progress);
  assert(locked && sensorCalibrationBusy() && locks == 1);
  pollImuCalibration();
  assert(!imuReads && !notifications);
  acknowledgeCalibrationLock();
  assert(!strcmp(startSensorCalibration("AIRSPEED"), "BUSY"));
  for (unsigned i = 0; i < 1500; ++i) {
    const uint32_t release = nowUs;
    pollImuCalibration();
    assert(nowUs - release <= 2000);
    nowUs = release + 2000;
    servicePanel();
    if (i == 749) {
      panelTicks(200);
      assert(verify(Page::Imu, Layout::Progress).progress == 50);
    }
  }
  assert(imuReads == 1500 * Imu::calibrationReadsPerPoll && notifications == 1 && !saves && !angleReads);
  serviceCalibrationParameters();
  panelTicks(200);
  assert(!strcmp(verify(Page::Imu, Layout::Message).fields[1], "PENDING"));
  pending = false;
  panelTicks(200);
  assert(!strcmp(verify(Page::Imu, Layout::Message).fields[1], "SAVED"));
  back();
  back();
  back(); // List, overview, clear focus.
  const auto home = verify(Page::Home, Layout::Home);
  assert(!strcmp(home.log, "--"));
  next(8);
  verify(Page::Gcs, Layout::Home);
  next();
  verify(Page::SD, Layout::Home);
  // Include both the aircraft ID and log number in the same selection rectangle.
  uint8_t plain[SCREEN_BYTES];
  Oled::draw(home, plain);
  for (unsigned i = 0; i < sizeof(plain); ++i) {
    const bool inHeader = i / SCREEN_WIDTH < 2 && i % SCREEN_WIDTH < 63;
    assert((plain[i] ^ Wire1.screen[i]) == (inHeader ? 0xff : 0));
  }
  for (int x = 0; x < SCREEN_WIDTH; ++x)
    assert(plain[2 * SCREEN_WIDTH + x] & (1u << 1)); // solid divider at y=17
  for (int i = 0; i < 6; ++i) {
    auto selected = home;
    selected.page = Page(int(Page::Can) + i);
    uint8_t actual[SCREEN_BYTES];
    Oled::draw(selected, actual);
    for (int y = 0; y < SCREEN_HEIGHT; ++y)
      for (int x = 0; x < SCREEN_WIDTH; ++x) {
        const int dx = x - (i % 2) * 65, dy = y - 19 - (i / 2) * 15;
        const int pos = y / 8 * SCREEN_WIDTH + x;
        const bool changed = ((actual[pos] ^ plain[pos]) & (1u << (y % 8))) != 0;
        assert(changed == (dx >= 0 && dx < 63 && dy >= 0 && dy < 14));
      }
  }
  enter();
  assert(!strcmp(verify(Page::SD).fields[3], "NO SD"));
  back();
  back();
  // MT6701 is accessible only through the ground station calibration API.
  assert(!sensorCalibrationBusy() && angleReads == 0);
  assert(!startSensorCalibration("ROTATE"));
  assert(sensorCalibrationBusy() && !strcmp(sensorCalibrationSnapshot().sensor, "ROTATE"));
  pollRotateCalibration();
  assert(!angleReads);
  acknowledgeCalibrationLock();
  pollImuCalibration();
  pollRotateCalibration();
  pollRotateCalibration();
  assert(angleReads == 1 && notifications == 2 && saves == 1);
  serviceCalibrationParameters();
  assert(saves == 2 && !sensorCalibrationBusy());
  assert(!strcmp(sensorCalibrationSnapshot().storage, "PENDING"));
  pending = false;
  assert(!strcmp(sensorCalibrationSnapshot().storage, "SAVED"));
  panelTicks(250);
  verify(Page::Home, Layout::Home);
  validAngle = false;
  assert(!startSensorCalibration("ROTATE"));
  acknowledgeCalibrationLock();
  pollRotateCalibration();
  assert(!strcmp(sensorCalibrationSnapshot().error, "SENSOR_INVALID") && notifications == 2);

  validAngle = true;
  next(6);
  enter();
  verify(Page::Air);
  next(2);
  enter();
  next();
  enter();
  assert(airspeedCalibrationActive());
  pollAirspeedCalibration();
  assert(!pressureReads && airspeedCalibrationActive());
  acknowledgeCalibrationLock();
  for (unsigned i = 0; i < 101; ++i) {
    assert(!zeros);
    nowUs += 20000;
    fresh = i != 5;
    pollAirspeedCalibration();
  }
  assert(zeros == 1 && pressureReads == 101 && !airspeedCalibrationActive());
  assert(!strcmp(sensorCalibrationSnapshot().storage, "VOLATILE") && saves == 2);
  assert(!startSensorCalibration("AIRSPEED"));
  nowUs += 15001000;
  pollAirspeedCalibration();
  assert(!strcmp(sensorCalibrationSnapshot().error, "SENSOR_TIMEOUT"));
  assert(!startSensorCalibration("IMU"));
  acknowledgeCalibrationLock();
  reboot = true;
  pollImuCalibration();
  assert(!strcmp(sensorCalibrationSnapshot().error, "CANCELLED") && !criticalDepth);

  reboot = false;
  panelTicks(5000);
  back();
  back();
  back();
  verify(Page::Home, Layout::Home);

  next(2);
  enter();
  next();
  panelTicks(6200); // Inactivity cancels a selected YES.
  verify(Page::Lock, Layout::Home);
  enter();
  assert(!verify(Page::Lock, Layout::Confirm).yes);
  enter(); // A cancelled prompt also preserves the cursor.
  assert(locked);
  verify(Page::Lock, Layout::Home);
  enter();
  back();
  verify(Page::Lock, Layout::Home);
  maintenance = true;
  enter();
  next();
  enter();
  const auto attempts = lockRequests;
  const auto refused = verify(Page::Lock, Layout::Failure);
  assert(refused.locked && !strcmp(refused.fields[0], "NO") && !refused.fields[1][0]);
  maintenance = false;
  enter();
  assert(!strcmp(verify(Page::Lock, Layout::Reason).fields[0], "PARAM BUSY"));
  enter();
  assert(verify(Page::Lock, Layout::Home).locked && lockRequests == attempts);
  enter();
  Wire1.fail = true;
  next();
  enter();
  assert(locked);
  Wire1.fail = false;
  panelTicks(500);
  back();
  back();
  verify(Page::Home, Layout::Home);
  next(2);
  enter();
  next();
  enter();
  assert(!locked);
  assert(!verify(Page::Lock, Layout::Home).locked);
  enter();
  assert(!verify(Page::Lock, Layout::Confirm).yes);
  enter();
  assert(!locked);
  assert(!strcmp(requestButtonImuCalibration(), "LOCK_REQUIRED") && !locked);
  next();
  verify(Page::Can, Layout::Home);
  next();
  enter();
  next(5);
  enter();
  assert(!locked && !sensorCalibrationBusy());
  auto denied = verify(Page::Imu, Layout::Failure);
  assert(!strcmp(denied.fields[0], "NO") && !denied.fields[1][0]);
  enter();
  assert(!strcmp(verify(Page::Imu, Layout::Reason).fields[0], "LOCK FIRST"));
  assert(!locked && !sensorCalibrationBusy());
  back();
  verify(Page::Imu, Layout::Failure);
  back();
  back();
  back();
  next(2);
  enter();
  next();
  enter();
  assert(locked);
  assert(verify(Page::Lock, Layout::Home).locked);
  next();
  verify(Page::Can, Layout::Home);
  back(); // Only a long left press on the overview clears the selection.
  verify(Page::Home, Layout::Home);
  checkDeviceStates();

#if USE_GPS_M8N
  gpsSample.online = gpsSample.valid = true;
  gpsSample.receivedMs = millis();
  gpsSample.raw.fixType = 3;
  gpsSample.raw.latE7 = -345678912;
  gpsSample.raw.lonE7 = 1081234567;
  gpsSample.raw.satellites = 12;
#endif
  panelTicks(300);
  const auto bytes = Wire1.bytes, locksBefore = busLocks;
  for (int i = 0; i < 100; ++i) {
    att[0] += 0.001f;
#if USE_GPS_M8N
    ++gpsSample.raw.latE7;
    gpsSample.raw.satellites = 10 + i % 4;
#endif
    panelTicks(100);
  }
  assert(Wire1.bytes == bytes && busLocks == locksBefore);
  can.fresh = 1;
  panelTicks(300);
  const auto delta = Wire1.bytes - bytes;
  assert(delta > 0 && delta < 100);
  assert(!strcmp(verify(Page::Home, Layout::Home).fields[0], "NO"));
  printf("OK home: 10s idle, 0 OLED bytes, 0 bus locks; CAN change: %u bytes\n", delta);
  can.fresh = 0;
  panelTicks(300);
  assert(!strcmp(verify(Page::Home, Layout::Home).fields[0], "--"));
  can.fresh = 1;
  next(3);
  enter();
  assert(!strcmp(verify(Page::Can).fields[3], "1/2"));
  back();
  next();
  enter();
  auto angles = verify(Page::Imu);
  assert(!strcmp(angles.fields[0], "ROLL") && !strcmp(angles.fields[2], "PITCH") &&
         !strcmp(angles.fields[4], "YAW") && !strncmp(angles.fields[1], "+5.7", 4));
  const auto unchanged = Wire1.bytes;
  att[0] += 0.00001f;
  panelTicks(300);
  assert(Wire1.bytes == unchanged);
  att[0] += 0.1f;
  panelTicks(300);
  assert(Wire1.bytes > unchanged);
  next(5);
  enter();
  next();
  enter();
  acknowledgeCalibrationLock();
  validImu = false;
  pollImuCalibration();
  panelTicks(300);
  const auto failed = verify(Page::Imu, Layout::Failure);
  assert(!strcmp(failed.fields[0], "NO") && !failed.fields[1][0]);
  panelTicks(5000);
  verify(Page::Imu, Layout::Failure);
  const auto requestsBefore = locks;
  enter();
  const auto why = verify(Page::Imu, Layout::Reason);
  assert(!strcmp(why.fields[0], "SENSOR") && !strcmp(why.fields[1], "INVALID"));
  assert(!sensorCalibrationBusy() && locks == requestsBefore);
  enter();
  verify(Page::Imu);
  validImu = true;
  back();
  back();
#if USE_GPS_M8N
  next(7);
  enter();
  auto gps = verify(Page::Gps);
  assert(!strcmp(gps.fields[0], "SAT") && !strcmp(gps.fields[2], "S") && !strcmp(gps.fields[4], "E") &&
         !strncmp(gps.fields[5], "108.123457", 10));
  gpsSample.valid = false;
  panelTicks(300);
  gps = verify(Page::Gps);
  assert(!strcmp(gps.fields[3], "LOW QUAL") && !strcmp(gps.fields[5], "--"));
  gpsSample.online = false;
  panelTicks(300);
  assert(!strcmp(verify(Page::Gps).fields[1], "TIMEOUT"));
#endif
  puts("OK panel: buttons, confirmations, timeouts, failed I2C, partial pages, IMU/GPS, independent "
       "calibration");
}

int main() {
  checkCalibration();
  puts("OK calibration: sensor ownership, lock, save, timeout, fresh pressure");
}
