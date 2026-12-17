#include "parameters/radio_tuning.h"
#include "parameters/parameter_text.h"
#include "parameters/parameter_service.h"
#include "radio_comm/radio_comm.h"
#include <math.h>
#include <stdio.h>

namespace RadioTuning {
Binding bindings[Count]{};

namespace {
struct Channel {
  const FlightParameter *target = nullptr;
  float previous = 0;
  bool active = false;
};
Channel channels[Count];

bool supported(unsigned slot) {
#if defined USE_SBUS_RX
  return slot < Count;
#elif defined USE_PWM_RX || defined USE_PPM_RX
  return FirstChannel + slot <= 6;
#else
  return false;
#endif
}

bool eligible(const FlightParameter &p) {
  if (p.readOnly || p.storage != ParameterStorage::SD ||
      p.effect != ParameterEffect::Immediate) return false;
  if (!strcmp(p.group, "Attitude") || !strcmp(p.group, "Control") ||
      !strcmp(p.group, "Configuration")) return true;
  if (!strcmp(p.group, "Airspeed"))
    return strcmp(p.name, "airspeed_min") && strcmp(p.name, "airspeed_max");
  return !strcmp(p.group, "INDI") && strcmp(p.name, "indi_pitch_up_rad") &&
      strcmp(p.name, "indi_pitch_down_rad") && strcmp(p.name, "indi_pitch_pwm_to_rad_k");
}

// The existing SD format is numeric. Bind by name, independent of registry order.
int32_t keyFor(const char *name) {
  return ParameterText::checksum(reinterpret_cast<const uint8_t *>(name), strlen(name)) & INT32_MAX;
}

bool validLevels(const FlightParameter &p, const Binding &b) {
  if (!b.levels) return true;
  if (b.levels < 2 || b.levels > MaxLevels) return false;
  if (!p.integer) return true;
  // Two-state switches retain their own thresholds. No duplicate integer levels.
  return !(p.minimum == 0 && p.maximum == 1) && b.levels <= fabsf(b.high - b.low) + 1;
}

bool isSwitch(const FlightParameter &p) {
  return p.integer && p.minimum == 0 && p.maximum == 1;
}

float mappedValue(const FlightParameter &p, const Binding &b, float input) {
  if (isSwitch(p)) {
    const float threshold = !strcmp(p.name, "brake_enabled") ? 0.2f : 0.0f;
    return input <= threshold ? b.low : b.high;
  }
  double t = (static_cast<double>(input) + 1.0) * 0.5;
  if (b.levels) {
    const int intervals = b.levels - 1;
    t = round(t * intervals) / intervals;
  }
  const double value = b.low + (static_cast<double>(b.high) - b.low) * t;
  return static_cast<float>(p.integer ? round(value) : value);
}

} // namespace

const char *stageBindings(const FlightParameter *table, size_t count, char *const *fields,
                          Binding *result, char *const *levels, double *snapshot) {
  for (unsigned slot = 0; slot < Count; ++slot, fields += 3) {
    auto &b = result[slot];
    b = {};
    const char *name = fields[0];
    uint32_t n = 0;
    if (levels && (!ParameterRecord::parseUnsigned(levels[slot], n) || n > MaxLevels)) return "RANGE";
    if (!strcmp(name, "OFF")) {
      if (n) return "RANGE";
      continue;
    }
    if (!supported(slot)) return "CHANNEL";
    const size_t index = findParameterIndex(table, count, name);
    if (index == count || !eligible(table[index])) return "NOT_TUNABLE";
    double low, high;
    if (!ParameterRecord::parseValue(table[index], fields[1], low) ||
        !ParameterRecord::parseValue(table[index], fields[2], high) || low == high) return "RANGE";
    b = {keyFor(name), static_cast<float>(low), static_cast<float>(high), static_cast<int32_t>(n)};
    if (!validLevels(table[index], b)) return "RANGE";
    if (!b.key) return "CONFLICT";
    for (size_t i = 0; i < count; ++i)
      if (i != index && eligible(table[i]) && keyFor(table[i].name) == b.key) return "CONFLICT";
    for (unsigned j = 0; j < slot; ++j)
      if (result[j].key == b.key) return "CONFLICT";

    // Commit a valid receiver position and the binding in the same SD transaction.
    float input;
    if (readTuningChannel(FirstChannel + slot, input))
      snapshot[index] = mappedValue(table[index], b, input);
  }
  return nullptr;
}

void resolve(const FlightParameter *table, size_t count) {
  for (unsigned i = 0; i < Count; ++i) {
    auto &ch = channels[i];
    ch = {};
    const auto &b = bindings[i];
    if (!b.key || !supported(i)) continue;
    unsigned matches = 0;
    for (const auto &binding : bindings) matches += binding.key == b.key;
    if (matches != 1) continue;
    if (b.low == b.high) continue;
    const FlightParameter *match = nullptr;
    for (size_t j = 0; j < count; ++j) {
      if (!eligible(table[j]) || keyFor(table[j].name) != b.key) continue;
      if (match) { match = nullptr; break; }
      match = &table[j];
    }
    if (match && validLevels(*match, b) && validParameterValue(*match, b.low) &&
        validParameterValue(*match, b.high))
      ch.target = match;
  }
}

void clearActivity() {
  for (auto &ch : channels) ch.active = false;
}

void update() {
  for (unsigned i = 0; i < Count; ++i) {
    auto &ch = channels[i];
    if (!ch.target) continue;
    float input;
    if (!readTuningChannel(FirstChannel + i, input)) {
      ch.active = false;
      continue;
    }
    const auto &b = bindings[i];
    // Apply the first valid sample even when a switch has not moved since boot.
    if (ch.active) {
      if (input == ch.previous) continue;
      if (!ch.target->integer && !b.levels && fabsf(input - ch.previous) < 0.006f &&
          input != -1.0f && input != 0.0f && input != 1.0f) continue;
    }
    const float value = mappedValue(*ch.target, b, input);
    if (ch.active && isSwitch(*ch.target) && value == mappedValue(*ch.target, b, ch.previous))
      continue;
    if (ch.target->read() == value || saveParameterValue(ch.target->name, value)) {
      ch.previous = input;
      ch.active = true;
    }
  }
}

void describe(unsigned slot, char *text, size_t capacity) {
  const auto &ch = channels[slot];
  const auto &b = bindings[slot];
  if (!ch.target) {
    snprintf(text, capacity, "%s", b.key ? "INVALID" : "OFF");
    return;
  }
  snprintf(text, capacity, "%s,%.9g,%.9g,%.9g,%u", ch.target->name,
           b.low, b.high, ch.target->read(), unsigned(ch.active));
}
} // namespace RadioTuning
