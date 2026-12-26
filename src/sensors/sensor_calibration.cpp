#include "sensors/sensor_calibration.h"
#include "sensors/sensor_processing.h"
#include "sensors/imu_sampling.h"
#include "parameters/parameter_service.h"
#include "logging/parameter_storage.h"
#include "system/flight_lock.h"
#include "system/flight_tasks.h"
#include "system/device_reboot.h"
#include "system/rtos_sync.h"
#include <Arduino.h>
#include <string.h>

namespace {
SensorCalibrationSnapshot job{"NONE", "IDLE", "NONE", "NONE", 0};
enum class Job { Idle, Imu, Airspeed, Rotate, SaveImu, SaveRotate };
Job phase = Job::Idle;
ParameterStore::WriteVersion calibrationWrite{};
bool safeOutputApplied = false;
uint32_t startedAt = 0;
unsigned samples = 0;
double sums[6]{}, pressureSquares = 0;
float result[6]{};
// 1500 次 2 ms 调度约 3 s，每次读取数量由传感器总线决定。
constexpr unsigned IMU_SAMPLES = 1500 * Imu::calibrationReadsPerPoll, AIRSPEED_SAMPLES = 100;
bool finiteValue(float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7f800000u) != 0x7f800000u;
}
void finish(const char *error, const char *storage = "NONE") {
  TaskCriticalSection guard;
  job.error = error ? error : "NONE";
  job.status = error ? "FAILED" : "APPLIED";
  job.storage = storage;
  if (!error) job.progress = 100;
  if (job.fromButton) {
    const char *notice = error ? "IMU calibration failed\n" : "IMU calibration applied\n";
    queueUsbDiagnosticOutput(notice, strlen(notice));
  }
  phase = Job::Idle;
}
const char *beginJob(Job kind, bool fromButton = false) {
  TaskCriticalSection guard;
  if (phase != Job::Idle || parameterMaintenanceBusy()) return "BUSY";
  if (!isFlightLocked()) return "LOCK_REQUIRED";
  if (parameterRebootRequired() || deviceRebootPending()) return "REBOOT_REQUIRED";
#if !COFLY_BUILD_HIL && !defined(COFLY_BUILD_SIL)
  // A job without an acquisition task would never be polled, even for timeout.
  const auto sensors = detectedAuxiliarySensors();
  if ((kind == Job::Airspeed && !sensors.airspeed) ||
      (kind == Job::Rotate && !sensors.rotate)) return "SENSOR_NOT_CONNECTED";
#endif
  const char *name = kind == Job::Airspeed ? "AIRSPEED" : kind == Job::Rotate ? "ROTATE" : "IMU";
  job = {name, "RUNNING", "NONE", "NONE", 0, fromButton};
  phase = kind;
  safeOutputApplied = false;
#if !COFLY_BUILD_HIL
  requestLockedOutput();
#endif
  samples = 0;
  memset(sums, 0, sizeof(sums));
  pressureSquares = 0;
  startedAt = millis();
  return nullptr;
}
}

bool sensorCalibrationBusy() { TaskCriticalSection guard; return phase != Job::Idle; }
bool airspeedCalibrationActive() { TaskCriticalSection guard; return phase == Job::Airspeed; }

SensorCalibrationSnapshot sensorCalibrationSnapshot() {
  TaskCriticalSection guard;
  if (phase == Job::Idle && !strcmp(job.storage, "PENDING") && ParameterStore::saved(calibrationWrite))
    job.storage = "SAVED";
  return job;
}

const char *startSensorCalibration(const char *sensor) {
  if (!strcmp(sensor, "AIRSPEED")) return beginJob(Job::Airspeed);
  if (!strcmp(sensor, "ROTATE")) return beginJob(Job::Rotate);
  if (!strcmp(sensor, "IMU") || !strcmp(sensor, "GYRO") || !strcmp(sensor, "ACCEL"))
    return beginJob(Job::Imu);
  return "UNSUPPORTED_SENSOR";
}

const char *requestButtonImuCalibration() {
  TaskCriticalSection guard;
  setFlightLocked(true);
  const char *error = beginJob(Job::Imu, true);
  const char *notice = error ? "IMU calibration rejected\n" :
                               "IMU calibration started; keep level and still\n";
  queueUsbDiagnosticOutput(notice, strlen(notice));
  return error;
}

void acknowledgeCalibrationLock() {
  TaskCriticalSection guard;
  if (phase != Job::Idle && isFlightLocked()) safeOutputApplied = true;
}

// 只有当前作业对应的任务能推进采样。锁定输出确认由 Mixer 发送。
static bool readyToSample(Job owner) {
  bool confirmed;
  {
    TaskCriticalSection guard;
    if (phase != owner) return false;
    confirmed = safeOutputApplied;
  }
  if (!isFlightLocked() || parameterRebootRequired() || deviceRebootPending()) {
    finish("CANCELLED");
    return false;
  }
  if (millis() - startedAt > 15000u) {
    finish("SENSOR_TIMEOUT");
    return false;
  }
  return confirmed;
}

void pollRotateCalibration() {
  if (!readyToSample(Job::Rotate)) return;
  if (!readRotateCalibrationSample(result[0])) { finish("SENSOR_INVALID"); return; }
  TaskCriticalSection guard;
  phase = Job::SaveRotate;
#if !COFLY_BUILD_HIL && !defined(COFLY_BUILD_SIL)
  notifyParameterTask();
#endif
}

void pollImuCalibration() {
  if (!readyToSample(Job::Imu)) return;
  // Button and GCS share one raw average. The operator keeps the aircraft level and still.
  float values[6]{};
  for (unsigned n = 0; n < Imu::calibrationReadsPerPoll && samples < IMU_SAMPLES; ++n) {
    if (!readImuCalibrationSample(values)) { finish("SENSOR_INVALID"); return; }
    for (unsigned i = 0; i < 6; ++i) sums[i] += values[i];
    ++samples;
    if (n + 1 < Imu::calibrationReadsPerPoll) delayMicroseconds(100);
  }
  TaskCriticalSection guard;
  job.progress = samples * 100u / IMU_SAMPLES;
  if (samples == IMU_SAMPLES) {
    for (unsigned i = 0; i < 6; ++i) result[i] = sums[i] / samples;
    result[2] -= 1.0f;
    phase = Job::SaveImu;
#if !COFLY_BUILD_HIL && !defined(COFLY_BUILD_SIL)
    notifyParameterTask();
#endif
  }
}

void pollAirspeedCalibration() {
  if (!readyToSample(Job::Airspeed)) return;
  // AirSensor 仅在 20 ms 发布时刻推进校零，遇到旧压力数据时等下次采样。
  float pressure;
  if (!readAirspeedCalibrationSample(pressure)) return;
  sums[0] += pressure;
  pressureSquares += static_cast<double>(pressure) * pressure;
  ++samples;
  { TaskCriticalSection guard; job.progress = samples * 100u / AIRSPEED_SAMPLES; }
  if (samples < AIRSPEED_SAMPLES) return;
  const double mean = sums[0] / samples;
  // Pressure is PSI; allow 10 Pa standard deviation during no-wind zeroing.
  if (!finiteValue(static_cast<float>(mean)) || pressureSquares / samples - mean * mean > 0.0000021) {
    finish("KEEP_NO_WIND");
    return;
  }
  applyAirspeedCalibration(static_cast<float>(mean));
  finish(nullptr, "VOLATILE");
}

void serviceCalibrationParameters() {
  Job kind;
  {
    TaskCriticalSection guard;
    kind = phase;
  }
  if (kind != Job::SaveImu && kind != Job::SaveRotate) return;
  if (parameterRebootRequired() || deviceRebootPending() || !isFlightLocked()) {
    finish("CANCELLED");
    return;
  }
  // Only Parameters writes this revision. Readers consult it after finish publishes Idle.
  const bool accepted = kind == Job::SaveImu
      ? saveImuCalibrationParameters(result, calibrationWrite)
      : saveRotateCalibrationParameter(result[0], calibrationWrite);
  if (accepted) finish(nullptr, "PENDING");
  else finish("SAVE_FAILED");
}
