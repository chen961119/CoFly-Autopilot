#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "hmi/oled_view.h"
#include "config/aircraft_config.h"
#include "gps/gps.h"
#include "links/interaircraft_comm.h"
#include "logger/logger.h"
#include "math/units.h"
#include "radio/radio_comm.h"
#include "sensors/sensor_processing.h"
#include "tasks/scheduler.h"
#include "tasks/shared_state.h"
#include "telemetry/telemetry.h"
#include <cstdio>
#include <cstring>

namespace Oled {
namespace {
constexpr const char *missing = "--";
const char *ok(bool value) { return value ? "OK" : "NO"; }
bool recent(uint32_t ms) { return ms && uint32_t(millis() - ms) <= 250; }
bool airValid(const AuxiliarySampleTimes &t) {
  return t.airspeedZeroed && recent(t.pressureMs) && recent(t.airspeedMs);
}
bool imuFresh(const ImuPipelineStats &t) { return recent(t.gyroMs) && recent(t.accelMs); }

const char *canText(const CanDisplayStatus &link) {
  if (aircraftIsSingle()) return missing;
  if (aircraftId() != 1) {
    if (link.commandAgeMs <= AircraftSensorLink::FRESH_INTERVAL_MS) return "OK";
    return link.invalid ? "NO" : missing;
  }
  if (!link.fresh) return link.invalid ? "NO" : missing;
  return ok(link.fresh == aircraftCount() - 1);
}
const char *groundText(GroundContact contact) {
  return contact.online() ? ok(!contact.stalled) : missing;
}
const char *radioText() {
  if (aircraftId() != 1) return missing;
  SharedStateGuard guard;
  const auto state = radioInputStatus();
  if (state == RadioInputStatus::Missing || state == RadioInputStatus::Timeout) return missing;
  return ok(state == RadioInputStatus::Valid);
}
const char *gpsText() {
#if USE_GPS_M8N
  const auto gps = Gps::read();
  return gps.online ? ok(gps.valid) : missing;
#else
  return missing;
#endif
}

void overview(View &v) {
  // Do not compare raw samples, sequence numbers, or ages on the overview.
  logLabel(v);
  const auto imu = imuPipelineStats();
  const bool gyro = recent(imu.gyroMs), accel = recent(imu.accelMs);
  const auto air = lastAuxiliarySampleTimes();
  std::strcpy(v.fields[0], canText(canDisplayStatus()));
  std::strcpy(v.fields[1], gyro || accel ? ok(gyro && accel && imuCalibrationValid()) : missing);
  std::strcpy(v.fields[2], radioText());
  std::strcpy(v.fields[3], recent(air.airspeedRxMs) ? ok(airValid(air)) : missing);
  std::strcpy(v.fields[4], gpsText());
  std::strcpy(v.fields[5], groundText(lastGroundContact()));
}

// Store only the three visible rows, including the final displayed precision.
struct Rows {
  View &v;
  int first;
  template <typename... Args> void row(int index, const char *key, const char *format, Args... args) {
    if (index < first || index >= first + 3) return;
    const int n = 2 * (index - first);
    auto &value = v.fields[n + 1];
    std::snprintf(v.fields[n], sizeof(v.fields[n]), "%s", key);
    const int length = std::snprintf(value, sizeof(value), format, args...);
    if (length < 0 || length + std::strlen(key) > 12) {
      std::memset(value, 0, sizeof(value));
      std::strcpy(value, "--");
    }
  }
  void angle(int index, const char *name, float rad) {
    row(index, name, "%+.1f\xF8", double(Units::toDegrees(rad)));
  }
#if USE_GPS_M8N
  void coordinate(int index, int32_t e7, const char *positive, const char *negative) {
    const uint32_t e6 = (uint32_t(e7 < 0 ? -int64_t(e7) : e7) + 5) / 10;
    row(index, e7 < 0 ? negative : positive, "%u.%06u\xF8", unsigned(e6 / 1000000),
        unsigned(e6 % 1000000));
  }
#endif
};

void gpsRows(Rows &out) {
#if USE_GPS_M8N
  const auto sample = Gps::read();
  const auto &raw = sample.raw;
  if (sample.online)
    out.row(0, "SAT", "%02u", unsigned(raw.satellites));
  else
    out.row(0, "RX", "%s", sample.receivedMs ? "TIMEOUT" : "WAIT");
  if (sample.online && sample.valid) {
    out.coordinate(1, raw.latE7, "N", "S");
    out.coordinate(2, raw.lonE7, "E", "W");
    out.row(3, "ALT", "%.1fm", double(sample.hMsl));
    out.row(4, "GS", "%.1fm/s", double(sample.groundSpeed));
    out.row(7, "HACC", "%.1fm", double(raw.hAcc));
    out.row(8, "PDOP", "%.1f", double(raw.pdop));
  } else {
    out.row(1, "GPS", "%s",
            !sample.online                         ? "NO DATA"
            : raw.fixType == 3 || raw.fixType == 4 ? "LOW QUAL"
                                                   : "NO FIX");
    out.row(2, "POS", "--");
    out.row(3, "ALT", "--");
    out.row(4, "GS", "--");
    out.row(7, "HACC", "--");
    out.row(8, "PDOP", "--");
  }
  const char *fix = raw.fixType == 3   ? "3D"
                    : raw.fixType == 4 ? "GNSS+DR"
                    : raw.fixType == 2 ? "2D"
                    : raw.fixType == 1 ? "DR"
                                       : "NONE";
  out.row(5, "FIX", "%s", sample.online ? fix : missing);
  out.row(6, "VALID", "%s", sample.online ? ok(sample.valid) : missing);
#else
  out.row(0, "GPS", "OFF");
  out.row(1, "SAT", "--");
  out.row(2, "FIX", "--");
#endif
}
} // namespace

uint8_t rowCount(Page page) {
  if (page == Page::Imu) return 6;
#if USE_GPS_M8N
  if (page == Page::Gps) return 9;
#endif
  return 3;
}

bool readyForCalibration(Page page) {
  if (page == Page::Imu) return imuFresh(imuPipelineStats());
  // A missing zero may be the reason to calibrate.
  return page == Page::Air && recent(lastAuxiliarySampleTimes().pressureMs);
}

FLASHMEM void logLabel(View &v) {
  v.id = aircraftConfigurationValid() ? char('A' + aircraftId() - 1) : '?';
  switch (loggerStatus()) {
  case LoggerStatus::Recording: {
    const unsigned n = loggerFileNumber();
    v.log[0] = '#';
    v.log[1] = '0' + n / 100 % 10;
    v.log[2] = '0' + n / 10 % 10;
    v.log[3] = '0' + n % 10;
    break;
  }
  case LoggerStatus::Paused:
    std::strcpy(v.log, "#PAU");
    break;
  case LoggerStatus::Checking:
    std::strcpy(v.log, "#CHK");
    break;
  case LoggerStatus::NoCard:
    std::strcpy(v.log, missing);
    break;
  case LoggerStatus::Error:
    std::strcpy(v.log, "NO");
    break;
  }
}

FLASHMEM void statusPage(View &v) {
  if (v.layout == Layout::Home) {
    overview(v);
    return;
  }
  v.count = rowCount(v.page);
  const int first = v.selected == 0 ? 0 : v.selected + 1 == v.count ? v.count - 3 : v.selected - 1;
  Rows out{v, first};
  switch (v.page) {
  case Page::Imu: {
    const auto stats = imuPipelineStats();
    float angles[3];
    {
      SharedStateGuard guard;
      std::memcpy(angles, att, sizeof(angles));
    }
    if (imuFresh(stats)) {
      out.angle(0, "ROLL", angles[0]);
      out.angle(1, "PITCH", angles[1]);
      out.angle(2, "YAW", angles[2]);
    } else {
      out.row(0, "GYRO", "%s", recent(stats.gyroMs) ? "OK" : "TIMEOUT");
      out.row(1, "ACC", "%s", recent(stats.accelMs) ? "OK" : "TIMEOUT");
      out.row(2, "ATT", "--");
    }
    out.row(3, "GYRO", "%s", ok(recent(stats.gyroMs)));
    out.row(4, "ACC", "%s", ok(recent(stats.accelMs)));
    out.row(5, "IMU CAL", "%s >", ok(imuCalibrationValid()));
    break;
  }
  case Page::Gps:
    gpsRows(out);
    break;
  case Page::Can: {
    const auto link = canDisplayStatus();
    if (aircraftIsSingle()) {
      out.row(0, "CAN", "OFF");
      out.row(1, "NODE", "A");
      out.row(2, "ROLE", "SOLO");
    } else if (aircraftId() == 1) {
      out.row(0, "CAN FD", "%s",
              link.fresh == aircraftCount() - 1 ? "OK"
              : link.fresh                      ? "PART"
              : link.invalid                    ? "BAD RX"
                                                : "NO RX");
      out.row(1, "RX", "%u/%d", unsigned(link.fresh), aircraftCount() - 1);
      out.row(2, "TIMEOUT", "%d", aircraftCount() - 1 - link.fresh);
    } else {
      out.row(0, "FROM", "A");
      out.row(1, "CMD", "%s",
              link.commandAgeMs <= AircraftSensorLink::FRESH_INTERVAL_MS ? "OK"
              : link.invalid                                             ? "INVALID"
              : link.commandAgeMs == UINT32_MAX                          ? "NONE"
                                                                         : "TIMEOUT");
      if (link.commandAgeMs == UINT32_MAX)
        out.row(2, "AGE", "--");
      else if (link.commandAgeMs > 1000)
        out.row(2, "AGE", ">1s");
      else
        out.row(2, "AGE", "%ums", unsigned(link.commandAgeMs));
    }
    break;
  }
  case Page::Radio: {
    if (aircraftId() != 1) {
      out.row(0, "SOURCE", "A");
      out.row(1, "CMD", "%s", canText(canDisplayStatus()));
      out.row(2, "LOCAL", "--");
      break;
    }
    RadioInputStatus state;
    int ch;
    uint32_t expiry;
    {
      SharedStateGuard guard;
      state = radioInputStatus();
      ch = radio_channel1_raw;
      expiry = radioExpiryDelayMs();
    }
    const bool valid = state == RadioInputStatus::Valid;
    const char *label = valid                                 ? "OK"
                        : state == RadioInputStatus::Missing  ? "NO INPUT"
                        : state == RadioInputStatus::Timeout  ? "TIMEOUT"
                        : state == RadioInputStatus::Failsafe ? "FAILSAFE"
                                                              : "INVALID";
    out.row(0, "RC", "%s", label);
    if (valid && expiry <= 251)
      out.row(1, "AGE", "%ums", 251u - unsigned(expiry));
    else
      out.row(1, "AGE", "--");
    if (valid)
      out.row(2, "CH1", "%dus", ch);
    else
      out.row(2, "CH1", "--");
    break;
  }
  case Page::Air: {
    const auto t = lastAuxiliarySampleTimes();
    float speed, pressure;
    {
      SharedStateGuard guard;
      speed = airspeed;
      pressure = airspeedDiagnostics().differentialPa;
    }
    if (airValid(t))
      out.row(0, "AS", "%.1fm/s", double(speed));
    else
      out.row(0, "AS", "%s",
              !t.airspeedRxMs           ? "NO DATA"
              : !recent(t.airspeedRxMs) ? "TIMEOUT"
              : !recent(t.pressureMs)   ? "BAD DATA"
              : !t.airspeedZeroed       ? "NEED ZERO"
                                        : "STALE");
    if (recent(t.pressureMs))
      out.row(1, "DP", "%.0fPa", double(pressure));
    else
      out.row(1, "DP", "--");
    out.row(2, "ZERO", "%s >", ok(t.airspeedZeroed));
    break;
  }
  case Page::Gcs: {
    const auto contact = lastGroundContact();
    const bool online = contact.online();
    out.row(0, "GCS", "%s", online && contact.stalled ? "TX STALL" : groundText(contact));
    out.row(1, "RX", "%s",
            online                        ? (contact.sd ? "SD" : "PING")
            : contact.ageMs == UINT32_MAX ? "NO PING"
                                          : "TIMEOUT");
    if (online)
      out.row(2, "AGE", "%u.%us", unsigned(contact.ageMs / 1000), unsigned(contact.ageMs / 100 % 10));
    else
      out.row(2, "AGE", "%s", contact.ageMs == UINT32_MAX ? missing : ">3s");
    break;
  }
  case Page::SD: {
    const auto status = loggerStatus();
    if (status == LoggerStatus::Recording || status == LoggerStatus::Paused)
      out.row(0, "LOG", "%03u", loggerFileNumber());
    else
      out.row(0, "LOG", "--");
    out.row(1, "WRITE", "%s",
            status == LoggerStatus::Recording  ? "OK"
            : status == LoggerStatus::Checking ? "CHK"
            : status == LoggerStatus::Paused   ? "PAUSE"
            : status == LoggerStatus::Error    ? "ERR"
                                               : "NO SD");
    if (status == LoggerStatus::Error)
      out.row(2, "FAIL", "%u", unsigned(flightLogWriteFailures()));
    else if (loggerCardMiB())
      out.row(2, "SIZE", "%uMiB", unsigned(loggerCardMiB()));
    else
      out.row(2, "SIZE", "--");
    break;
  }
  default:
    break;
  }
}
} // namespace Oled
#endif
