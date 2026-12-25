#include "logging/parameter_storage.h"
#include "logging/flight_storage.h"
#include "parameters/parameter_eeprom.h"
#include "parameters/parameter_sd.h"
#include "parameters/parameter_save_debounce.h"
#include "ground_station_service/sd_file_service.h"
#include "system/flight_tasks.h"
#include "system/rtos_sync.h"
#include <Arduino.h>

namespace ParameterStore {
namespace {
struct Pending {
  ParameterSaveDebounce timer;
  uint32_t version = 0, savedVersion = 0;
  Result result = Result::None;
};
Pending sd, ee;
const FlightParameter *table;
size_t count;
const double *configured;
#ifdef DMAMEM
DMAMEM
#endif
double snapshot[PARAMETER_COUNT_LIMIT];

Pending &state(ParameterStorage medium) {
  return medium == ParameterStorage::SD ? sd : ee;
}

bool retireMigratedSources(const double *values) {
  for (size_t i = 0; i < count; ++i)
    if (table[i].storage == ParameterStorage::SD && hasEEPROMMigrationSource(table[i]))
      return saveEEPROMParameters(values, true);
  return true;
}

bool writePending(ParameterStorage medium, bool force) {
  const bool onSD = medium == ParameterStorage::SD;
  auto &p = state(medium);
  uint32_t version;
  {
    // Match the critical section used to publish a complete RAM transaction.
    // Never access a device or a file while holding it.
    TaskCriticalSection guard;
    if (!p.timer.dirty || (onSD && !ParameterSD::saveEnabled)) return true;
    if (!force && !p.timer.due(millis())) return true;
    if (onSD && sdFileSessionActive()) return false;
    version = p.version;
    for (size_t i = 0; i < count; ++i)
      snapshot[i] = configured ? configured[i] : table[i].read();
  }
  Result result = Result::Failed;
  if (!onSD) {
    if (saveEEPROMParameters(snapshot)) result = Result::Saved;
  } else if (ParameterSD::save(snapshot)) {
    result = retireMigratedSources(snapshot) ? Result::Saved : Result::MigrationPending;
  }
  {
    TaskCriticalSection guard;
    // Even if a newer edit arrived during I/O, an earlier snapshot was verified.
    // Only that revision is durable. Keep the newer deadline and notice intact.
    if (result == Result::Saved) p.savedVersion = version;
    if (p.version != version) return false;
    p.timer.completed(result == Result::Saved, millis());
    p.result = result;
  }
#if !COFLY_BUILD_HIL
  notifyParameterTask();
#endif
  return result == Result::Saved;
}
} // namespace

void initialize(const FlightParameter *registry, size_t size, const double *hilValues) {
  table = registry;
  count = size <= PARAMETER_COUNT_LIMIT ? size : 0;
  configured = hilValues;
  sd = {};
  ee = {};
}

void changed(ParameterStorage medium) {
  {
    TaskCriticalSection guard;
    auto &p = state(medium);
    ++p.version;
    p.timer.changed(millis());
    p.result = Result::None;
  }
  wakeStorage();
}

WriteVersion currentVersion(ParameterStorage medium) {
  TaskCriticalSection guard;
  return {medium, state(medium).version};
}

bool saved(WriteVersion target) {
  TaskCriticalSection guard;
  // Compare sequence numbers across uint32_t wrap (less than 2^31 edits apart).
  return state(target.medium).savedVersion - target.revision < 0x80000000u;
}

bool dirty(ParameterStorage medium) {
  TaskCriticalSection guard;
  return state(medium).timer.dirty;
}

Result takeResult(ParameterStorage medium) {
  TaskCriticalSection guard;
  auto &p = state(medium);
  const Result result = p.result;
  p.result = Result::None;
  return result;
}

uint32_t nextDelayMs() {
  TaskCriticalSection guard;
  const uint32_t now = millis();
  auto delayFor = [now](const Pending &p) -> uint32_t {
    if (!p.timer.dirty) return UINT32_MAX;
    if (p.timer.due(now)) return 0;
    return ParameterSaveDebounce::delayMs - (now - p.timer.since);
  };
  uint32_t delay = delayFor(ee);
  if (ParameterSD::saveEnabled && !sdFileSessionActive()) {
    const uint32_t d = delayFor(sd);
    if (d < delay) delay = d;
  }
  return delay;
}

void service() {
  writePending(ParameterStorage::EEPROM, false);
  writePending(ParameterStorage::SD, false);
}

bool flush() {
  return runStorageOperation([](void *) {
    const bool eeOk = writePending(ParameterStorage::EEPROM, true);
    const bool sdOk = writePending(ParameterStorage::SD, true);
    return eeOk && sdOk;
  }, nullptr);
}

bool commitSD(const double *values) {
  // The calling transaction keeps its private candidate alive until verified.
  struct Request { const double *values; } request{values};
  return runStorageOperation([](void *context) {
    if (sdFileSessionActive() || !ParameterSD::save(static_cast<Request *>(context)->values))
      return false;
    TaskCriticalSection guard;
    sd.savedVersion = sd.version;
    sd.timer.completed(true, millis());
    sd.result = Result::None;
    return true;
  }, &request);
}

bool migrateSD(const double *values) {
  // Boot already runs on Storage. Preserve the old schema until verified.
  return ParameterSD::save(values, true) && retireMigratedSources(values);
}
} // namespace ParameterStore
