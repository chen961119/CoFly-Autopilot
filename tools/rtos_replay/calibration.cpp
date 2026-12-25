// Sequential replay of the real calibration jobs. Replace only peripherals and task notifications.
#include <Arduino.h>
#include <FreeRTOS.h>
#include <cstdio>
#include <Adafruit_SSD1306.h>
#include "interface/human_interface.h"
#include "logging/logger.h"
#include "parameters/parameter_service.h"
#include "logging/parameter_storage.h"
#include "sensors/imu_sampling.h"
#include "sensors/sensor_calibration.h"
#include "sensors/strain_frame.h"
#include "system/device_reboot.h"
#include "system/flight_lock.h"
#include "system/flight_tasks.h"

namespace {
unsigned locks, notifications, imuReads, angleReads, pressureReads, zeros, saves;
bool locked, reboot, pending, validAngle = true, validImu = true, fresh = true;
}
unsigned long current_time = 0;
float att[3]{}, relativeAngle_ready = 0;
int aircraftId() { return 1; }
bool aircraftConfigurationValid() { return true; }
bool imuCalibrationValid() { return saves != 0; }
bool rotateSensorValid() { return false; }
LoggerStatus loggerStatus() { return LoggerStatus::NoCard; }
unsigned loggerFileNumber() { return 0; }
bool isFlightLocked() { return locked; }
void setFlightLocked(bool value) { locked = value; }
bool deviceRebootPending() { return reboot; }
bool parameterRebootRequired() { return false; }
bool parameterMaintenanceBusy() { return false; }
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
    ProcessButtonState();
    nowUs += 2000;
  }
}

static void checkCalibration() {
  assert(!strcmp(startSensorCalibration("ROTATE"), "LOCK_REQUIRED"));
  initializeHumanInterface();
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
  // HAPS50-CAN SW1 -> U20.16 (D41). D31 is CAN TX.
  levels[31] = LOW;
  panelTicks(1100);
  levels[31] = HIGH;
  levels[41] = LOW;
  panelTicks(80);
  levels[41] = HIGH;
  panelTicks(20);
  assert(!sensorCalibrationBusy() && !locked);
  levels[41] = LOW;
  panelTicks(1000);
  assert(!sensorCalibrationBusy() && !locked);
  panelTicks(2);
  printf("SW1 1s: locked=%d busy=%d D31_mode=%d D41_mode=%d LED1=%d LED2=%d\n",
         locked, sensorCalibrationBusy(), pinModes[31], pinModes[41], levels[33], levels[32]);
  fflush(stdout);
  assert(locked && sensorCalibrationBusy() && locks == 1);
  assert(pinModes[41] == INPUT_PULLUP && pinModes[36] == INPUT_PULLUP && pinModes[31] == 0);
  assert(levels[33] == HIGH && levels[32] == HIGH);
  displayAttitude();
  assert(panelText.find("IMU CAL") != std::string::npos);
  pollImuCalibration();
  assert(locked && locks == 1 && !imuReads && !notifications);
  acknowledgeCalibrationLock();
  assert(!strcmp(startSensorCalibration("AIRSPEED"), "BUSY"));
  pollAirspeedCalibration();
  pollRotateCalibration();
  assert(!pressureReads && !angleReads && !imuReads);
  for (unsigned i = 0; i < 1500; ++i) {
    const uint32_t release = nowUs;
    ProcessButtonState();
    pollImuCalibration();
    // The 100 us inter-read delays are included in the IMU task's 2 ms period.
    assert(nowUs - release <= 2000);
    nowUs = release + 2000;
    if (i == 749 || i == 1449) displayAttitude();
    if (i == 749)
      assert(panelText.find("50%") != std::string::npos);
  }
  assert(imuReads == 1500 * Imu::calibrationReadsPerPoll && notifications == 1 && !saves);
  serviceCalibrationParameters();
  assert(saves == 1 && !strcmp(sensorCalibrationSnapshot().storage, "PENDING"));
  displayAttitude();
  assert(panelText.find("APPLIED") != std::string::npos && panelText.find("SAVED") == std::string::npos);
  pending = false;
  assert(!strcmp(sensorCalibrationSnapshot().storage, "SAVED"));
  panelTicks(2000);
  displayAttitude();
  assert(panelText.find("SAVED") != std::string::npos);
  assert(locks == 1 && saves == 1 && !sensorCalibrationBusy());
  levels[41] = HIGH;
  panelTicks(2200);
  displayAttitude();
  assert(panelText.find("Roll: ") != std::string::npos);

  levels[36] = LOW;
  panelTicks(80);
  levels[36] = HIGH;
  panelTicks(20);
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
  validAngle = false;
  assert(!startSensorCalibration("ROTATE"));
  acknowledgeCalibrationLock();
  pollRotateCalibration();
  assert(!strcmp(sensorCalibrationSnapshot().error, "SENSOR_INVALID") && notifications == 2);

  assert(!startSensorCalibration("AIRSPEED"));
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
  assert(!startSensorCalibration("AIRSPEED"));
  levels[41] = LOW;
  panelTicks(1100);
  displayAttitude();
  assert(airspeedCalibrationActive() && panelText.find("BUSY") != std::string::npos);
  levels[41] = HIGH;
  panelTicks(20);
  nowUs += 15001000;
  pollAirspeedCalibration();
  validImu = false;
  levels[41] = LOW;
  panelTicks(1100);
  acknowledgeCalibrationLock();
  pollImuCalibration();
  displayAttitude();
  assert(panelText.find("SENSOR_INVALID") != std::string::npos && saves == 2);
  assert(!sensorCalibrationBusy() && isFlightLocked());
  levels[41] = HIGH;
  levels[36] = LOW;
  panelTicks(1500);
  assert(!isFlightLocked());
  levels[36] = HIGH;
  panelTicks(20);
  assert(!sensorCalibrationBusy() && !criticalDepth);
  puts("OK HAPS50-CAN SW1/D41 IMU, SW3/D36 rotate and lock, LEDs, OLED progress, save, failure and busy");
}

static void checkStrain() {
  StrainFrameDecoder decoder;
  int32_t values[5]{};
  uint8_t frame[25] = {1, 3, 20, 0xff, 0xfe, 0xff, 0xff, 0x12, 0x34, 0x56, 0x78};
  const auto crc = modbusCrc16(frame, 23);
  frame[23] = crc;
  frame[24] = crc >> 8;
  frame[5] ^= 1;
  for (auto byte : frame) assert(!decoder.push(byte, values));
  frame[5] ^= 1;
  for (unsigned i = 0; i < 12; ++i) assert(!decoder.push(frame[i], values));
  for (unsigned i = 0; i < 24; ++i) assert(!decoder.push(frame[i], values));
  assert(values[0] == 0 && decoder.push(frame[24], values));
  assert(values[0] == -2 && values[1] == 0x56781234);
}

int main() {
  checkCalibration();
  checkStrain();
  puts("OK calibration: sensor ownership, lock, save, timeout, fresh pressure; strain CRC and recovery");
}
