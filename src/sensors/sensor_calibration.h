#pragma once
#include <stdint.h>

struct SensorCalibrationSnapshot {
  const char *sensor;
  const char *status; // IDLE, RUNNING, APPLIED, FAILED
  const char *error;
  const char *storage; // NONE, PENDING (ordinary delayed save), SAVED, VOLATILE
  uint8_t progress;
  bool fromButton = false;
};

// One aircraft-wide job, shared by USB/X6. nullptr means accepted.
const char *startSensorCalibration(const char *sensor);
void pollImuCalibration();
void pollRotateCalibration();
void pollAirspeedCalibration();
void acknowledgeCalibrationLock();
void serviceCalibrationParameters();
const char *requestButtonImuCalibration(); // nullptr on acceptance, otherwise the rejection reason
bool airspeedCalibrationActive();
bool sensorCalibrationBusy();
SensorCalibrationSnapshot sensorCalibrationSnapshot();

// Sensor-owned raw readings, before offsets/filtering. IMU units: g, deg/s.
bool readImuCalibrationSample(float values[6]);
bool readAirspeedCalibrationSample(float &pressure);
bool readRotateCalibrationSample(float &degrees);
void applyAirspeedCalibration(float pressure);
