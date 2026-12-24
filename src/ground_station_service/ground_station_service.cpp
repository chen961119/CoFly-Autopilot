#include "math/units.h"
#include "logging/flight_service_sample.h"
#include "control/control_modes.h"
#include "config/aircraft_config.h"
#include "ground_station_service/ground_station_service.h"
#include "sensors/filters.h"
#include "system/flight_lock.h"
#include "system/device_reboot.h"
#include "sensors/sensor_processing.h"
#include "sensors/sensor_calibration.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "radio_comm/radio_comm.h"
#include "parameters/parameter_service.h"
#include "parameters/radio_tuning.h"
#include "parameters/parameter_sd.h"
#include <Arduino.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const char *requestGroundCalibration(const char *sensor) { return startSensorCalibration(sensor); }
const char *requestGroundSensorSetting(const char *, const char *) { return "NOT_IMPLEMENTED"; }

namespace {
float groundAcceleration(float value) {
#if defined EXTIMU
  return value;
#else
  return Units::gravityUnits(value);
#endif
}

bool validId(const char *text, uint32_t &id) {
  if (!*text) return false;
  uint64_t value = 0;
  for (; *text; ++text) {
    if (*text < '0' || *text > '9') return false;
    value = value * 10 + (*text - '0');
    if (value > UINT32_MAX) return false;
  }
  id = static_cast<uint32_t>(value);
  return true;
}
// Ground station display only: use the original communications module's cached values.
// The original protocol reports freshness per branch, not per downstream node.
bool readGroundAircraftAttitude(const FlightServiceSample &sample, int id, float &roll, float &pitch) {
  if (!aircraftConfigurationValid() || !validAircraftConfiguration(id) || id == 0) return false;
  if (id == aircraftId()) {
    roll = Units::toDegrees(sample.att[0]);
    pitch = Units::toDegrees(sample.att[1]);
    return true;
  }
  if (id == 1 || id < aircraftId() || !(id % 2 == 0 ? sample.leftFresh : sample.rightFresh)) return false;
  roll = Units::toDegrees(sample.wingAttitude[id - 2][0]);
  pitch = Units::toDegrees(sample.wingAttitude[id - 2][1]);
  return true;
}

bool activeSensor(const char *name) {
  if (!strcmp(name, "AIRSPEED") || !strcmp(name, "ROTATE")) return true;
#if defined INTIMU
  if (!strcmp(name, "IMU") || !strcmp(name, "GYRO") || !strcmp(name, "ACCEL")) return true;
#endif
#if defined EXTIMU
  if (!strcmp(name, "EXTIMU")) return true;
#endif
  return false;
}

void calibrationReply(uint32_t id, const char *kind, char *response, size_t capacity) {
  const auto state = sensorCalibrationSnapshot();
  snprintf(response, capacity,
    "@COFLY\t%lu\t%s\tsensor=%s\tstatus=%s\tprogress=%u\terror=%s\tstorage=%s\n",
    static_cast<unsigned long>(id), kind, state.sensor, state.status,
    static_cast<unsigned>(state.progress), state.error, state.storage);
}
}

#if COFLY_BUILD_HIL
// [HIL OBS 2026-10-28 v1.0] 低频地面站格式化放Flash，普通实飞内存布局不变。
FLASHMEM __attribute__((noinline))
#endif
void handleGroundStationCommand(char *line, char *response, size_t capacity) {
  char *tokens[20], *save;
  size_t count = 0;
  uint32_t id = 0;
  for (char *p = strtok_r(line, " \t", &save); p; p = strtok_r(nullptr, " \t", &save)) {
    if (count == 20) { count = 0; break; }
    tokens[count++] = p;
  }
  if (count < 3 || !validId(tokens[2], id)) {
    snprintf(response, capacity, "@COFLY\t0\tERROR\tSYNTAX\tUse GCS CAPS/DATA id\n");
    return;
  }
  const char *code = "SYNTAX", *message = "Invalid GCS arguments";
#if !COFLY_BUILD_HIL
  // [HIL OBS 2026-10-28 v1.0] HIL不链接参数保存/重启分支，不能通过共享formatter绕过只读边界。
  constexpr size_t mappingFields = 3 + 3 * RadioTuning::Count;
  // Require four level fields: a shorter frame would collide with three-channel v2.
  if (!strcmp(tokens[1], "RC_MAP") && count == mappingFields + RadioTuning::Count) {
    code = saveRadioTuning(tokens + 3, tokens + mappingFields);
    if (code)
      snprintf(response, capacity, "@COFLY\t%lu\tERROR\t%s\tRC mapping rejected\n",
               static_cast<unsigned long>(id), code);
    else
      snprintf(response, capacity, "@COFLY\t%lu\tRC_MAP\tstatus=%s\n", static_cast<unsigned long>(id),
               ParameterSD::saveEnabled ? "SAVED" : "RAM_ONLY");
    return;
  }
  if (!strcmp(tokens[1], "RC_SAVE") && count == 19) {
    if (sensorCalibrationBusy()) { code = "BUSY"; message = "Sensor calibration in progress"; }
    else if (!isFlightLocked()) { code = "LOCK_REQUIRED"; message = "Lock aircraft before radio calibration"; }
    else if (!ParameterSD::saveEnabled) { code = "SD_DISABLED"; message = "SD parameter writes disabled"; }
    else if (!saveRadioCalibrationParameters(const_cast<const char *const *>(tokens + 3))) {
      code = "SAVE_FAILED"; message = "Invalid calibration or SD write failed; live parameters unchanged";
    } else {
      snprintf(response, capacity, "@COFLY\t%lu\tRC_SAVE\tstatus=SAVED\n", static_cast<unsigned long>(id));
      return;
    }
    snprintf(response, capacity, "@COFLY\t%lu\tERROR\t%s\t%s\n", static_cast<unsigned long>(id), code, message);
    return;
  }
  if (!strcmp(tokens[1], "REBOOT") && count == 3) {
    if (sensorCalibrationBusy()) {
      snprintf(response, capacity, "@COFLY\t%lu\tERROR\tBUSY\tSensor calibration in progress\n", static_cast<unsigned long>(id));
      return;
    }
    if (requestDeviceReboot())
      snprintf(response, capacity, "@COFLY\t%lu\tREBOOT\tstatus=REBOOTING\n", static_cast<unsigned long>(id));
    else
      snprintf(response, capacity, "@COFLY\t%lu\tERROR\t%s\t%s\n", static_cast<unsigned long>(id),
               isFlightLocked() ? "SAVE_FAILED" : "LOCK_REQUIRED",
               isFlightLocked() ? "Pending parameter writes failed; reboot cancelled" : "Lock aircraft before reboot");
    return;
  }
#endif
  if (!strcmp(tokens[1], "CAPS") && count == 3) {
    // The control task samples BMI088 into the legacy *_6050 variables. Do not
    // claim MPU6050 or BMP280 is sampled based on old config names.
#if defined INTIMU && defined USE_MPU6050_I2C
    const char *imu = "BMI088_SPI";
#elif defined INTIMU
    const char *imu = "BMI088_SAMPLING_CONFIG_MISMATCH";
#else
    const char *imu = "DISABLED";
#endif
#if defined EXTIMU
    const char *external = "ENABLED";
#else
    const char *external = "DISABLED";
#endif
#if defined USE_BAROMETER
    const char *barometer = barometerAvailable() ? "SAMPLED_2HZ" : "OFFLINE";
#else
    const char *barometer = "DISABLED";
#endif
#if defined USE_SBUS_RX
    const char *radio = "SBUS";
#elif defined USE_PPM_RX
    const char *radio = "PPM";
#elif defined USE_PWM_RX
    const char *radio = "PWM";
#else
    const char *radio = "DISABLED";
#endif
    snprintf(response, capacity,
      "@COFLY\t%lu\tCAPS\tversion=1\timu=%s\texternal=%s\tairspeed=MS4525\trotate=MT6701\tbarometer=%s\tradio=%s\tcalibration=SUPPORTED\tsensor_setting=STUB\tflight_modes=REMOVED\treboot=SUPPORTED\tradio_calibration=SUPPORTED\trc_map=3\tparam_reset_sd=1\tsd_files=USB_V1\tsd_block=4096\n",
      static_cast<unsigned long>(id), imu, external, barometer, radio);
    return;
  }
  if (!strcmp(tokens[1], "TIMES") && count == 3) {
    // Read diagnostics on demand. Keep the periodic DATA and CONFIG frames unchanged.
    const auto aux = lastAuxiliarySampleTimes();
    const auto links = lastLinkReceiveTimes();
    const int written = snprintf(response, capacity,
      "@COFLY\t%lu\tTIMES\tms=%lu\tairspeed_ms=%lu\trotate_ms=%lu\tstrain_ms=%lu\tbarometer_ms=%lu"
      "\tleft_ms=%lu\tright_ms=%lu\tparent_ms=%lu\tsbus_lost_frames=%lu\n",
      static_cast<unsigned long>(id), static_cast<unsigned long>(millis()),
      static_cast<unsigned long>(aux.airspeedMs), static_cast<unsigned long>(aux.rotateMs),
      static_cast<unsigned long>(aux.strainMs), static_cast<unsigned long>(aux.barometerMs),
      static_cast<unsigned long>(links.leftMs), static_cast<unsigned long>(links.rightMs),
      static_cast<unsigned long>(links.parentMs), static_cast<unsigned long>(sbusLostFrameCount()));
    if (written < 0 || static_cast<size_t>(written) >= capacity)
      snprintf(response, capacity, "@COFLY\t%lu\tERROR\tDATA_TOO_LONG\tTimestamps exceed frame capacity\n",
               static_cast<unsigned long>(id));
    return;
  }
  if (!strcmp(tokens[1], "DATA") && count == 3) {
    FlightServiceSample sample;
    copyFlightServiceSample(sample);
    const char *mode = sample.currentFlightMode == MANUAL_MODE ? "MANUAL" : "STABILIZE";
    // Snapshot existing measurements only. No invented ground speed/altitude.
    const bool relativeValid = sample.rotateValid;
    char tuning[RadioTuning::Count][MAX_PARAMETER_NAME + 64];
    for (unsigned slot = 0; slot < RadioTuning::Count; ++slot)
      RadioTuning::describe(slot, tuning[slot], sizeof(tuning[slot]));
    const int written = snprintf(response, capacity,
      "@COFLY\t%lu\tDATA\tms=%lu\troll=%.3f\tpitch=%.3f\tyaw=%.3f\tgx=%.3f\tgy=%.3f\tgz=%.3f\tax=%.3f\tay=%.3f\taz=%.3f\tairspeed=%.3f\tangle=%.3f\tangle_valid=%d\trc1=%d\trc2=%d\trc3=%d\trc4=%d\trc5=%d\trc6=%d\trc7=%d\trc8=%d\tn1=%.3f\tn2=%.3f\tn3=%.3f\tn4=%.3f\tn5=%.3f\tn6=%.3f\tn7=%.3f\tn8=%.3f\tmode=%s\tlocked=%d\tradio_valid=%d\tsd_param_save=%d\ttune5=%s\ttune6=%s\ttune7=%s\ttune8=%s\tlevels5=%d\tlevels6=%d\tlevels7=%d\tlevels8=%d\n",
      static_cast<unsigned long>(id), sample.sampledMs, Units::toDegrees(sample.att[0]), Units::toDegrees(sample.att[1]), Units::toDegrees(sample.att[2]),
      Units::toDegrees(sample.ang_vel[0]), Units::toDegrees(sample.ang_vel[1]), Units::toDegrees(sample.ang_vel[2]), groundAcceleration(sample.acc[0]), groundAcceleration(sample.acc[1]), groundAcceleration(sample.acc[2]),
      sample.airspeed, Units::toDegrees(sample.relativeAngle_ready), relativeValid, sample.radioRaw[0],
      sample.radioRaw[1], sample.radioRaw[2], sample.radioRaw[3], sample.radioRaw[4], sample.radioRaw[5], sample.radioRaw[6], sample.radioRaw[7],
      sample.radioNormalized[0], sample.radioNormalized[1], sample.radioNormalized[2], sample.radioNormalized[3],
      sample.radioNormalized[4], sample.radioNormalized[5], sample.radioNormalized[6], sample.radioNormalized[7],
      mode, sample.locked, sample.radioValid, static_cast<int>(ParameterSD::saveEnabled), tuning[0], tuning[1], tuning[2], tuning[3],
      int(RadioTuning::bindings[0].levels), int(RadioTuning::bindings[1].levels),
      int(RadioTuning::bindings[2].levels), int(RadioTuning::bindings[3].levels));
    if (written < 0 || static_cast<size_t>(written) >= capacity)
      snprintf(response, capacity, "@COFLY\t%lu\tERROR\tDATA_TOO_LONG\tMeasurement exceeds frame capacity\n",
               static_cast<unsigned long>(id));
    return;
  }
  if (!strcmp(tokens[1], "CONFIG") && count == 3) {
    FlightServiceSample sample;
    copyFlightServiceSample(sample);
    const unsigned master = aircraftConfigurationValid() && aircraftId() == 1;
    int written = snprintf(response, capacity,
      "@COFLY\t%lu\tCONFIG\tcount=%u\tmaster=%u\troll_a=%.3f\tab=%.3f\tac=%.3f\tbd=%.3f\tce=%.3f\tdf=%.3f\teg=%.3f\tleft_valid=%d\tright_valid=%d\taircraft_id=%d\tconfig_valid=%d\n",
      static_cast<unsigned long>(id), static_cast<unsigned>(aircraftCount()), master, Units::toDegrees(sample.att[0]),
      Units::toDegrees(sample.wingAttitude[0][0]) - Units::toDegrees(sample.att[0]), Units::toDegrees(sample.wingAttitude[1][0]) - Units::toDegrees(sample.att[0]), Units::toDegrees(sample.wingAttitude[2][0]) - Units::toDegrees(sample.wingAttitude[0][0]),
      Units::toDegrees(sample.wingAttitude[3][0]) - Units::toDegrees(sample.wingAttitude[1][0]), Units::toDegrees(sample.wingAttitude[4][0]) - Units::toDegrees(sample.wingAttitude[2][0]), Units::toDegrees(sample.wingAttitude[5][0]) - Units::toDegrees(sample.wingAttitude[3][0]),
      sample.leftFresh, sample.rightFresh,
      aircraftId(), aircraftConfigurationValid());
    // Per-aircraft attitude comes from local IMU or valid downstream slots.
    if (written > 0 && static_cast<size_t>(written) < capacity) {
      --written; // Replace the preceding LF with additional fields.
      for (int node = 1; node <= aircraftCount(); ++node) {
        float roll = 0, pitch = 0;
        const bool valid = readGroundAircraftAttitude(sample, node, roll, pitch);
        const int appended = snprintf(response + written, capacity - written,
          "\tr_%c=%.2f\tp_%c=%.2f\tv_%c=%d", 'a' + node - 1, roll, 'a' + node - 1, pitch, 'a' + node - 1, valid);
        if (appended < 0 || static_cast<size_t>(appended) >= capacity - written) { written = capacity; break; }
        written += appended;
      }
      if (static_cast<size_t>(written + 1) < capacity) {
        response[written++] = '\n'; response[written] = 0;
      } else written = capacity;
    }
    if (written < 0 || static_cast<size_t>(written) >= capacity)
      snprintf(response, capacity, "@COFLY\t%lu\tERROR\tDATA_TOO_LONG\tConfiguration exceeds frame capacity\n",
               static_cast<unsigned long>(id));
    return;
  }
#if !COFLY_BUILD_HIL
  if (!strcmp(tokens[1], "CAL_STATUS") && count == 3) {
    calibrationReply(id, "CAL_STATUS", response, capacity);
    return;
  }
  if (!strcmp(tokens[1], "CALIBRATE") && count == 4) {
    code = requestGroundCalibration(tokens[3]);
    if (!code) {
      calibrationReply(id, "CALIBRATE", response, capacity);
      return;
    }
    message = "Calibration rejected; lock aircraft and select a supported sensor";
  } else if (!strcmp(tokens[1], "SENSOR_SET") && count == 5 && activeSensor(tokens[3])) {
    requestGroundSensorSetting(tokens[3], tokens[4]); code = "NOT_IMPLEMENTED"; message = "Sensor setting reserved for V2";
  }
#endif
  snprintf(response, capacity, "@COFLY\t%lu\tERROR\t%s\t%s\n", static_cast<unsigned long>(id), code, message);
}
