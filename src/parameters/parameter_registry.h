#pragma once

#include <atomic>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum class ParameterStorage { SD, EEPROM };
enum class ParameterEffect { Immediate, Reboot };
#include "parameters/parameter_storage_config.h"
#include "config/aircraft_config.h"
#include "config/hil_config.h"
inline bool validParameterName(const char *name, size_t limit = MAX_PARAMETER_NAME) {
  if (!name || !*name)
    return false;
  size_t n = 0;
  for (; name[n]; ++n) {
    if (n == limit)
      return false;
    const char c = name[n];
    if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_'))
      return false;
  }
  return true;
}

// Parameter descriptors bind directly to live module variables.
// Bounds are input validation limits, not verified flight tuning ranges.
struct FlightParameter {
  const char *name;
  float *value;
  double minimum;
  double maximum;
  const char *group;
  const char *description;
  int32_t *integer = nullptr;
  ParameterStorage storage;
  ParameterEffect effect;
#if (!COFLY_BUILD_HIL || defined(COFLY_BUILD_SIL)) && COFLY_AIRCRAFT_COUNT == 3
  // Each aircraft owns one live registry. Sync metadata uses the alignment gaps
  // before defaultValue and after readOnly on Teensy, never the portable profile.
  mutable uint32_t syncKey = 0;
#endif
  double defaultValue;
  bool readOnly;
#if (!COFLY_BUILD_HIL || defined(COFLY_BUILD_SIL)) && COFLY_AIRCRAFT_COUNT == 3
  mutable uint8_t syncSlot = 0; // 1-based, zero if not selected
#endif
  FlightParameter(const char *n, float *v, double lo, double hi, const char *g,
                  const char *d, ParameterStorage s = ParameterStorage::SD,
                  ParameterEffect e = ParameterEffect::Immediate, bool ro = false)
      : name(n), value(v), minimum(lo), maximum(hi), group(g), description(d), storage(s),
        effect(e), defaultValue(*v), readOnly(ro) {}
  FlightParameter(const char *n, int32_t *v, double lo, double hi, const char *g,
                  const char *d, ParameterStorage s = ParameterStorage::SD,
                  ParameterEffect e = ParameterEffect::Immediate, bool ro = false)
      : name(n), value(nullptr), minimum(lo), maximum(hi), group(g), description(d),
        integer(v), storage(s), effect(e), defaultValue(*v), readOnly(ro) {}
  const char *type() const { return integer ? "int" : "float"; }
  double read() const { return integer ? static_cast<double>(*integer) : *value; }
  // One counter per aircraft, independent of SD persistence and the CAN checklist.
  // Boot/import and session rollback use write() directly to establish a baseline.
  inline static std::atomic<uint32_t> revision{0};
  bool writeRuntime(double v) const {
    const double previous = read();
    write(v);
    if (read() == previous) return false;
    revision.fetch_add(1, std::memory_order_relaxed);
    return true;
  }
  void write(double v) const {
    if (integer)
      *integer = static_cast<int32_t>(v);
    else
      *value = static_cast<float>(v);
  }
};

inline bool validParameterValue(const FlightParameter &p, double value) {
  uint64_t raw;
  memcpy(&raw, &value, sizeof(raw));
  if ((raw & UINT64_C(0x7ff0000000000000)) == UINT64_C(0x7ff0000000000000))
    return false;
  if (p.integer) {
    if (value < INT32_MIN || value > INT32_MAX || value != static_cast<int32_t>(value))
      return false;
  } else {
    const float f = static_cast<float>(value);
    uint32_t bits;
    memcpy(&bits, &f, sizeof(bits));
    if ((bits & 0x7f800000u) == 0x7f800000u)
      return false;
  }
  const size_t length = strlen(p.name);
  if (length >= 4 && (!strcmp(p.name + length - 4, "_rev") || !strcmp(p.name + length - 4, "_REV")) && value != -1 && value != 1)
    return false;
  return value >= p.minimum && value <= p.maximum;
}

const FlightParameter *flightParameterTable(size_t &count);

// Returns count when absent. Internal groups resolve names once during initialization.
inline size_t findParameterIndex(const FlightParameter *table, size_t count, const char *name) {
  if (!table || !name) return count;
  for (size_t i = 0; i < count; ++i)
    if (!strcmp(table[i].name, name)) return i;
  return count;
}
