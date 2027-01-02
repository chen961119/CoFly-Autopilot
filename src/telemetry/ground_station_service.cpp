#include "math/units.h"
#include "telemetry/x6_wire.h"
#include "logger/flight_service_sample.h"
#include "storage/parameter_storage.h"
#include "flight_mode_manager/control_modes.h"
#include "config/aircraft_config.h"
#include "telemetry/ground_station_service.h"
#include "imu/filters.h"
#include "imu/imu_config.h"
#include "system/flight_lock.h"
#include "tasks/scheduler.h"
#include "system/device_reboot.h"
#include "sensors/sensor_processing.h"
#include "sensors/sensor_calibration.h"
#include "links/interaircraft_comm.h"
#include "radio/radio_comm.h"
#include "parameters/parameter_service.h"
#include "parameters/radio_tuning.h"
#include "storage/parameter_sd.h"
#include <Arduino.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const char *requestGroundCalibration(const char *sensor) { return startSensorCalibration(sensor); }
const char *requestGroundSensorSetting(const char *, const char *) { return "NOT_IMPLEMENTED"; }

namespace {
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
  if (!strcmp(name, "IMU") || !strcmp(name, "GYRO") || !strcmp(name, "ACCEL")) return true;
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
#if !COFLY_BUILD_HIL
uint32_t groundCalibrationRevision() {
  // USB and X6 share this single state in the telemetry task. Never compare
  // sample timestamps, GPS coordinates or running frame counts for equality.
  struct State {
    uint32_t flags, baud;
    float zero;
    const char *sensor, *status, *error, *storage;
    bool operator==(const State &other) const {
      return flags == other.flags && baud == other.baud && zero == other.zero &&
             !strcmp(sensor, other.sensor) && !strcmp(status, other.status) &&
             !strcmp(error, other.error) && !strcmp(storage, other.storage);
    }
  };
  static State previous{};
  static uint32_t revision = 0;
  const auto aux = lastAuxiliarySampleTimes();
  const auto imu = imuPipelineStats();
  const auto job = sensorCalibrationSnapshot();
  const uint32_t now = millis();
  // Match sensor_panel.py: absent, stale, or fresh. Read the clock after the samples.
  auto freshness = [now](uint32_t stamp) -> uint32_t {
    return !stamp ? 0u : now - stamp <= 250u ? 2u : 1u;
  };
  State current{
    freshness(imu.gyroMs) | (freshness(imu.accelMs) << 2) |
    (freshness(aux.airspeedRxMs) << 4) | (freshness(aux.pressureMs) << 6) |
    (freshness(aux.rotateMs) << 8) | (uint32_t(aux.airspeedZeroed) << 10) |
    (uint32_t(imuCalibrationValid()) << 11),
    0, aux.rotateZero, job.sensor, job.status, job.error, job.storage
  };
#if USE_GPS_M8N
  Gps::Diagnostics diag;
  const auto gps = Gps::read(&diag);
  current.baud = diag.baud;
  current.flags |= (uint32_t(gps.online) << 12) | (uint32_t(gps.valid) << 13) |
                   (uint32_t(diag.configured) << 14) | (uint32_t(diag.frames != 0) << 15) |
                   (uint32_t(gps.raw.fixType) << 16) | (uint32_t(gps.raw.satellites) << 24);
#endif
  if (previous.status && !(current == previous)) ++revision;
  previous = current;
  return revision;
}

size_t x6GroundSample(bool config, bool requested, uint32_t id, char *dst, size_t size) {
  FlightServiceSample s;
  copyFlightServiceSample(s);
  if (!config) {
    X6::Writer w(dst, size, requested ? X6::DataReply : X6::Data, id);
    w.put32(s.sampledMs);
    for (float v : s.att) w.real(Units::toDegrees(v));
    for (float v : s.ang_vel) w.real(Units::toDegrees(v));
    for (float v : s.acc) w.real(Units::gravityUnits(v));
    w.real(s.airspeed);
    for (int v : s.radioRaw) w.put16(v);
    w.byte(s.currentFlightMode == MANUAL_MODE ? 0 : 1);
    w.byte(s.locked | (s.radioValid << 1) | (bool(RadioTuning::readStatus().sdSave) << 2) |
           (s.airspeedStatus.readOk << 3));
    return w.finish();
  }
  const int local = aircraftConfigurationValid() ? aircraftId() : 0;
  X6::Writer w(dst, size, requested ? X6::ConfigReply : X6::Config, id);
  w.put32(s.sampledMs);
  w.byte(aircraftCount());
  w.byte(local);
  w.byte((local != 0) | (s.leftFresh << 1) | (s.rightFresh << 2));
  uint8_t valid = 0;
  float roll[7]{}, pitch[7]{};
  for (int i=0; i<aircraftCount(); ++i)
    if (i+1 != local && readGroundAircraftAttitude(s,i+1,roll[i],pitch[i])) valid |= 1u << i;
  w.byte(valid);
  // Only downstream aircraft have slots. A ground station on B never receives A.
  for (int i=1; i<aircraftCount(); ++i) {
    if (local>1 && (i+1 <= local || (i+1)%2 != local%2)) continue;
    w.real(roll[i]);
    w.real(pitch[i]);
  }
  return w.finish();
}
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
  if (!strcmp(tokens[1], "SYNC") && (count == 3 || count == 5)) {
    parameterSyncCommand(id, count == 5 ? tokens[3] : nullptr, count == 5 ? tokens[4] : nullptr,
                         response, capacity);
    return;
  }
  constexpr size_t mappingFields = 3 + 3 * RadioTuning::Count;
  // Require four level fields: a shorter frame would collide with three-channel v2.
  if (!strcmp(tokens[1], "RC_MAP") && count == mappingFields + RadioTuning::Count) {
    code = saveRadioTuning(tokens + 3, tokens + mappingFields);
    if (code)
      snprintf(response, capacity, "@COFLY\t%lu\tERROR\t%s\tRC mapping rejected\n",
               static_cast<unsigned long>(id), code);
    else
      snprintf(response, capacity, "@COFLY\t%lu\tRC_MAP\tstatus=%s\n", static_cast<unsigned long>(id),
               !ParameterSD::saveEnabled ? "RAM_ONLY" :
               ParameterStore::dirty(ParameterStorage::SD) ? "PENDING" : "SAVED");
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
#if defined USE_SBUS_RX
    const char *radio = "SBUS";
#elif defined USE_PPM_RX
    const char *radio = "PPM";
#elif defined USE_PWM_RX
    const char *radio = "PWM";
#else
    const char *radio = "DISABLED";
#endif
#if COFLY_BUILD_HIL
    const char *stream = "";
#elif USE_GPS_M8N
    // 保留旧地面站使用的接收机系列。模块型号表示板级配置，在线状态由 TIMES 报告。
    const char *stream = "\tstream=1\trev_heartbeat=1\tgps=M8N\tgps_module=CUAV_NEO_V2";
#else
    const char *stream = "\tstream=1\trev_heartbeat=1";
#endif
#if !COFLY_BUILD_HIL && COFLY_AIRCRAFT_COUNT == 3
    const char *sync = aircraftConfigurationValid() ? "\tparam_sync=2" : "";
#else
    const char *sync = "";
#endif
    snprintf(response, capacity,
      "@COFLY\t%lu\tCAPS\tversion=1\timu=%s\timu_sampled=1\tairspeed=MS4525\trotate=MT6701\tradio=%s\tcalibration=SUPPORTED\tsensor_setting=STUB\tflight_modes=REMOVED\treboot=SUPPORTED\tradio_calibration=SUPPORTED\trc_map=3\tparam_reset_sd=1\tsd_files=USB_V1\tsd_block=4096\tgit_commit=%s%s%s\n",
      static_cast<unsigned long>(id), Imu::name, radio, COFLY_GIT_COMMIT, sync, stream);
    return;
  }
  if (!strcmp(tokens[1], "TIMES") && count == 3) {
    // Read diagnostics on demand. Keep the periodic DATA and CONFIG frames unchanged.
    const auto aux = lastAuxiliarySampleTimes();
    const auto links = lastLinkReceiveTimes();
    const auto imu = imuPipelineStats();
    const char *extra = "";
#if USE_GPS_M8N && !COFLY_BUILD_HIL
    char gpsInfo[352];
    Gps::Diagnostics diag;
    const auto gps = Gps::read(&diag);
    snprintf(gpsInfo, sizeof(gpsInfo),
      "\tgps_online=%d\tgps_valid=%d\tgps_fix=%u\tgps_sv=%u\tgps_frames=%lu\tgps_baud=%lu\tgps_cfg=%d"
      "\tgps_ck=%lu\tgps_uart=%lu\tgps_order=%lu\tgps_cfg_err=%lu"
      "\tgps_lat_e7=%ld\tgps_lon_e7=%ld\tgps_msl=%.2f\tgps_speed=%.2f",
      int(gps.online), int(gps.valid), unsigned(gps.raw.fixType), unsigned(gps.raw.satellites),
      static_cast<unsigned long>(diag.frames), static_cast<unsigned long>(diag.baud), int(diag.configured),
      static_cast<unsigned long>(diag.checksumErrors), static_cast<unsigned long>(diag.uartErrors),
      static_cast<unsigned long>(diag.outOfOrder), static_cast<unsigned long>(diag.configErrors),
      static_cast<long>(gps.raw.latE7), static_cast<long>(gps.raw.lonE7), gps.hMsl, gps.groundSpeed);
    extra = gpsInfo;
#endif
    const int written = snprintf(response, capacity,
      "@COFLY\t%lu\tTIMES\tms=%lu\tairspeed_ms=%lu\trotate_ms=%lu"
      "\tleft_ms=%lu\tright_ms=%lu\tparent_ms=%lu\tsbus_lost_frames=%lu"
      "\tgyro_ms=%lu\taccel_ms=%lu\tairspeed_rx_ms=%lu\tpressure_ms=%lu"
      "\tairspeed_zeroed=%d\timu_calibrated=%d\tmt_zero=%.9g%s\n",
      static_cast<unsigned long>(id), static_cast<unsigned long>(millis()),
      static_cast<unsigned long>(aux.airspeedMs), static_cast<unsigned long>(aux.rotateMs),
      static_cast<unsigned long>(links.leftMs), static_cast<unsigned long>(links.rightMs),
      static_cast<unsigned long>(links.parentMs), static_cast<unsigned long>(sbusLostFrameCount()),
      static_cast<unsigned long>(imu.gyroMs), static_cast<unsigned long>(imu.accelMs),
      static_cast<unsigned long>(aux.airspeedRxMs), static_cast<unsigned long>(aux.pressureMs),
      int(aux.airspeedZeroed), int(imuCalibrationValid()), aux.rotateZero, extra);
    if (written < 0 || static_cast<size_t>(written) >= capacity)
      snprintf(response, capacity, "@COFLY\t%lu\tERROR\tDATA_TOO_LONG\tTimestamps exceed frame capacity\n",
               static_cast<unsigned long>(id));
    return;
  }
  if (!strcmp(tokens[1], "DATA") && count == 3) {
    formatGroundData(id, response, capacity);
    return;
  }
  if (!strcmp(tokens[1], "CONFIG") && count == 3) {
    formatGroundConfiguration(id, response, capacity);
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
    message = !strcmp(code, "SENSOR_NOT_CONNECTED")
        ? "Sensor not detected at startup"
        : "Calibration rejected; lock aircraft and select a supported sensor";
  } else if (!strcmp(tokens[1], "SENSOR_SET") && count == 5 && activeSensor(tokens[3])) {
    requestGroundSensorSetting(tokens[3], tokens[4]); code = "NOT_IMPLEMENTED"; message = "Sensor setting reserved for V2";
  }
#endif
  snprintf(response, capacity, "@COFLY\t%lu\tERROR\t%s\t%s\n", static_cast<unsigned long>(id), code, message);
}

#if COFLY_BUILD_HIL
FLASHMEM __attribute__((noinline))
#endif
void formatGroundData(uint32_t id, char *response, size_t capacity) {
  FlightServiceSample sample;
  copyFlightServiceSample(sample);
  const char *mode = sample.currentFlightMode == MANUAL_MODE ? "MANUAL" : "STABILIZE";
  // Snapshot existing measurements only. No invented ground speed/altitude.
  const bool relativeValid = sample.rotateValid;
  const auto status = RadioTuning::readStatus();
  char tuning[RadioTuning::Count][MAX_PARAMETER_NAME + 64];
  for (unsigned slot = 0; slot < RadioTuning::Count; ++slot)
    status.slots[slot].describe(tuning[slot], sizeof(tuning[slot]));
  const int written = snprintf(response, capacity,
    "@COFLY\t%lu\tDATA\tms=%lu\troll=%.3f\tpitch=%.3f\tyaw=%.3f\tgx=%.3f\tgy=%.3f\tgz=%.3f\tax=%.3f\tay=%.3f\taz=%.3f\tairspeed=%.3f\tangle=%.3f\tangle_valid=%d\trc1=%d\trc2=%d\trc3=%d\trc4=%d\trc5=%d\trc6=%d\trc7=%d\trc8=%d\tn1=%.3f\tn2=%.3f\tn3=%.3f\tn4=%.3f\tn5=%.3f\tn6=%.3f\tn7=%.3f\tn8=%.3f\tmode=%s\tlocked=%d\tradio_valid=%d\tsd_param_save=%d\ttune5=%s\ttune6=%s\ttune7=%s\ttune8=%s\tlevels5=%d\tlevels6=%d\tlevels7=%d\tlevels8=%d\n",
    static_cast<unsigned long>(id), sample.sampledMs, Units::toDegrees(sample.att[0]), Units::toDegrees(sample.att[1]), Units::toDegrees(sample.att[2]),
    Units::toDegrees(sample.ang_vel[0]), Units::toDegrees(sample.ang_vel[1]), Units::toDegrees(sample.ang_vel[2]), Units::gravityUnits(sample.acc[0]), Units::gravityUnits(sample.acc[1]), Units::gravityUnits(sample.acc[2]),
    sample.airspeed, Units::toDegrees(sample.relativeAngle_ready), relativeValid, sample.radioRaw[0],
    sample.radioRaw[1], sample.radioRaw[2], sample.radioRaw[3], sample.radioRaw[4], sample.radioRaw[5], sample.radioRaw[6], sample.radioRaw[7],
    sample.radioNormalized[0], sample.radioNormalized[1], sample.radioNormalized[2], sample.radioNormalized[3],
    sample.radioNormalized[4], sample.radioNormalized[5], sample.radioNormalized[6], sample.radioNormalized[7],
    mode, sample.locked, sample.radioValid, static_cast<int>(status.sdSave), tuning[0], tuning[1], tuning[2], tuning[3],
    int(status.slots[0].binding.levels), int(status.slots[1].binding.levels),
    int(status.slots[2].binding.levels), int(status.slots[3].binding.levels));
  if (written < 0 || static_cast<size_t>(written) >= capacity)
    snprintf(response, capacity, "@COFLY\t%lu\tERROR\tDATA_TOO_LONG\tMeasurement exceeds frame capacity\n",
             static_cast<unsigned long>(id));
}

#if COFLY_BUILD_HIL
FLASHMEM __attribute__((noinline))
#endif
void formatGroundConfiguration(uint32_t id, char *response, size_t capacity) {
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
}
