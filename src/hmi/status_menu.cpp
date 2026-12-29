#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "hmi/status_menu.h"
#include "config/aircraft_config.h"
#include "config/serial_config.h"
#include "parameters/parameter_service.h"
#include "sensors/sensor_calibration.h"
#include "sensors/sensor_processing.h"
#include "system/device_reboot.h"
#include "system/flight_lock.h"
#include <Arduino.h>
#include <cstdio>
#include <cstring>

namespace Oled {
namespace {
constexpr uint32_t debounceMs = 15, minTapMs = 35, holdMs = 650, expiryMs = 6000;
constexpr Page order[] = {Page::SD,    Page::Lock, Page::Can, Page::Imu,
                          Page::Radio, Page::Air,  Page::Gps, Page::Gcs};
struct Menu {
  Page page = Page::Home, cursor = Page::Home;
  Layout layout = Layout::Home;
  uint8_t selected = 0;
  bool yes = false, wasLocked = true, changed = true;
  uint32_t entered = 0, checked = 0;
  const char *notice = nullptr;
} menu;

void returnToList() {
  // Close the dialog without losing the selected home item.
  if (menu.page == Page::Lock) menu.page = Page::Home;
  menu.layout = menu.page == Page::Home ? Layout::Home : Layout::Detail;
  menu.changed = true;
  menu.yes = false;
  menu.notice = nullptr;
}

void message(const char *text, uint32_t now) {
  menu.layout = text ? Layout::Failure : Layout::Message;
  menu.notice = text;
  menu.entered = now;
  menu.changed = true;
}

const char *sensor() {
  if (menu.page == Page::Imu && menu.selected == 5) return "IMU";
  if (menu.page == Page::Air && menu.selected == 2) return "AIRSPEED";
  return nullptr;
}

bool canCalibrate(uint32_t now) {
  if (!sensor()) return false;
  if (!isFlightLocked())
    message("LOCK FIRST", now);
  else if (sensorCalibrationBusy() || parameterMaintenanceBusy())
    message("BUSY", now);
  else if (!readyForCalibration(menu.page))
    message("NO DATA", now);
  else
    return true;
  return false;
}

void confirm(uint32_t now) {
  if (!menu.yes || isFlightLocked() != menu.wasLocked || now - menu.entered >= expiryMs) {
    returnToList();
    return;
  }
  menu.yes = false;
  if (menu.page == Page::Lock) {
    // Apply only the target shown to the user. Keep the existing flight interlocks.
    setFlightLocked(!menu.wasLocked);
    if (isFlightLocked() == menu.wasLocked) {
      message(!imuCalibrationValid()       ? "IMU CAL REQ"
              : sensorCalibrationBusy()    ? "CAL BUSY"
              : parameterMaintenanceBusy() ? "PARAM BUSY"
                                           : "LOCKED",
              now);
    } else
      returnToList();
  } else if (canCalibrate(now)) {
    const char *error =
        menu.page == Page::Imu ? requestButtonImuCalibration() : startSensorCalibration(sensor());
    if (error)
      message(error, now);
    else
      menu.layout = Layout::Progress;
  }
}

bool overrideActive() {
  return parameterRebootRequired() || deviceRebootPending() || !aircraftConfigurationValid();
}
void alert(View &v, const char *a, const char *b, const char *c = "") {
  v.layout = Layout::Alert;
  std::snprintf(v.fields[0], sizeof(v.fields[0]), "%s", a);
  std::snprintf(v.fields[1], sizeof(v.fields[1]), "%s", b);
  std::snprintf(v.fields[2], sizeof(v.fields[2]), "%s", c);
}
} // namespace

Key pollKeys(uint32_t now) {
  // Reject keys held at boot and overlapping presses until a stable release.
  static uint8_t raw = 0, stable = 0;
  static uint32_t edge = 0, pressed = 0;
  static bool blocked = true, used = false;
  const uint8_t pins = (digitalRead(BoardPins::menuLeft) == LOW ? 1 : 0) |
                       (digitalRead(BoardPins::menuRight) == LOW ? 2 : 0);
  if (pins != raw) {
    raw = pins;
    edge = now;
  }
  if (pins == 3 || (stable && pins && stable != pins)) blocked = true;
  if (uint32_t(now - edge) < debounceMs) return Key::None;
  if (blocked) {
    if (!pins) {
      stable = 0;
      blocked = false;
    }
    return Key::None;
  }
  if (stable != pins) {
    const auto previous = stable;
    stable = pins;
    if (stable) {
      pressed = edge;
      used = false;
    } else if (!used && uint32_t(edge - pressed) >= minTapMs) {
      if (uint32_t(edge - pressed) >= holdMs) return previous == 1 ? Key::Back : Key::None;
      return previous == 1 ? Key::Next : Key::Confirm;
    }
  }
  if (stable && !used && uint32_t(now - pressed) >= holdMs) {
    used = true;
    if (stable == 1) return Key::Back;
  }
  return Key::None;
}

void cancelConfirmation() {
  if (menu.layout == Layout::Confirm) returnToList();
}

FLASHMEM void navigate(Key key, uint32_t now, const View *displayed) {
  if (key == Key::None || overrideActive() || menu.layout == Layout::Progress) return;
  menu.changed = true;
  if (key == Key::Back) {
    if (menu.layout == Layout::Home)
      menu.cursor = Page::Home;
    else if (menu.layout == Layout::Detail) {
      menu.page = Page::Home;
      menu.layout = Layout::Home;
    } else if (menu.layout == Layout::Reason)
      menu.layout = Layout::Failure;
    else
      returnToList();
    return;
  }
  if (menu.layout == Layout::Failure || menu.layout == Layout::Reason) {
    // Inspect the captured error without replaying the original operation.
    if (key == Key::Confirm) {
      if (menu.layout == Layout::Failure)
        menu.layout = Layout::Reason;
      else
        returnToList();
    }
    return;
  }
  if (menu.layout == Layout::Message) {
    returnToList();
    return;
  }
  if (menu.layout == Layout::Confirm) {
    if (now - menu.entered >= expiryMs || isFlightLocked() != menu.wasLocked) {
      returnToList();
      return;
    }
    if (key == Key::Next) {
      menu.yes = !menu.yes;
      menu.entered = now;
    } else if (!menu.yes)
      returnToList();
    else if (displayed && displayed->layout == Layout::Confirm && displayed->page == menu.page &&
             displayed->locked == menu.wasLocked && displayed->yes)
      confirm(now);
    return;
  }
  if (key == Key::Next) {
    if (menu.layout == Layout::Home) {
      unsigned i = 0;
      const unsigned n = sizeof(order) / sizeof(order[0]);
      while (i < n && order[i] != menu.cursor) ++i;
      menu.cursor = order[i == n ? 0 : (i + 1) % n];
    } else
      menu.selected = (menu.selected + 1) % rowCount(menu.page);
    return;
  }
  if (menu.layout == Layout::Home) {
    if (menu.cursor == Page::Home && !imuCalibrationValid()) menu.cursor = Page::Imu;
    if (menu.cursor == Page::Home) return;
    menu.page = menu.cursor;
    menu.selected = menu.page == Page::Imu && !imuCalibrationValid() ? 5 : 0;
    if (menu.page != Page::Lock) {
      menu.layout = Layout::Detail;
      return;
    }
  } else if (!canCalibrate(now))
    return;
  menu.wasLocked = isFlightLocked();
  menu.layout = Layout::Confirm;
  menu.yes = false;
  menu.entered = now;
}

bool updateDue(uint32_t now) {
  const uint32_t period = menu.layout == Layout::Detail && menu.page != Page::Imu ? 200 : 100;
  return menu.changed || uint32_t(now - menu.checked) >= period;
}

FLASHMEM View currentView(uint32_t now) {
  menu.changed = false;
  menu.checked = now;
  View v{};
  v.locked = isFlightLocked();
  if (overrideActive()) {
    cancelConfirmation();
    if (parameterRebootRequired() || deviceRebootPending())
      alert(v, "REBOOT", "REQUIRED");
    else
      alert(v, "SET ID/COUNT", "USB CONFIG");
    return v;
  }
  if (menu.layout == Layout::Confirm && (now - menu.entered >= expiryMs || v.locked != menu.wasLocked))
    returnToList();
  if (menu.layout == Layout::Message && now - menu.entered >= 4000) returnToList();
  if (menu.layout == Layout::Home && menu.cursor == Page::Home && !imuCalibrationValid()) {
    alert(v, "IMU CAL", "REQUIRED", "RIGHT: MENU");
    return v;
  }
  v.layout = menu.layout;
  v.page = menu.layout == Layout::Home ? menu.cursor : menu.page;
  if (v.layout == Layout::Home || v.layout == Layout::Detail) {
    if (v.layout == Layout::Detail) v.selected = menu.selected;
    statusPage(v);
  } else if (v.layout == Layout::Confirm) {
    v.yes = menu.yes;
    if (v.page == Page::Lock) logLabel(v);
  } else if (v.layout == Layout::Failure || v.layout == Layout::Reason) {
    if (v.page == Page::Lock) logLabel(v);
    if (v.layout == Layout::Failure) {
      std::strcpy(v.fields[0], "NO");
    } else {
      // Prefer breaking the firmware's error codes at word boundaries.
      const char *p = menu.notice;
      for (auto &line : v.fields) {
        if (!*p) break;
        size_t n = std::strlen(p);
        if (n > 12) {
          n = 12;
          while (n && p[n] != '_' && p[n] != ' ') --n;
          if (!n) n = 12;
        }
        for (size_t i = 0; i < n; ++i) line[i] = p[i] == '_' ? ' ' : p[i];
        p += n;
        while (*p == '_' || *p == ' ') ++p;
      }
    }
  } else {
    const auto job = sensorCalibrationSnapshot();
    const char *expected = sensor();
    if (!expected || std::strcmp(job.sensor, expected) != 0) {
      message("CHECK STATUS", now);
      return currentView(now);
    }
    if (!std::strcmp(job.status, "RUNNING")) {
      v.progress = job.progress;
      std::snprintf(v.fields[0], sizeof(v.fields[0]), "CAL %u%%", unsigned(job.progress));
    } else if (!std::strcmp(job.status, "FAILED")) {
      message(job.error, now);
      return currentView(now);
    } else {
      if (menu.layout == Layout::Progress) message(nullptr, now);
      v.layout = Layout::Message;
      const char *detail = !std::strcmp(job.storage, "VOLATILE") ? "RAM ONLY" : job.storage;
      std::strcpy(v.fields[0], "CAL APPLIED");
      std::snprintf(v.fields[1], sizeof(v.fields[1]), "%.12s", detail);
      if (std::strlen(detail) > 12) std::snprintf(v.fields[2], sizeof(v.fields[2]), "%.12s", detail + 12);
    }
  }
  return v;
}
} // namespace Oled
#endif
