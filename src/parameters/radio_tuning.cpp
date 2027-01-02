#include "parameters/radio_tuning.h"
#include "parameters/parameter_text.h"
#include "parameters/parameter_sync.h"
#include "storage/parameter_sd.h"
#include "tasks/shared_state.h"
#include "radio/radio_comm.h"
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

struct Input {
  float value = 0;
  bool valid = false;
};
Input processed[Count]{};

// 一次锁存 CH5～8，计算映射和参数校验时不占用临界区。
void captureInputs(Input (&inputs)[Count]) {
  SharedStateGuard guard;
  for (unsigned i = 0; i < Count; ++i)
    inputs[i].valid = readTuningChannel(FirstChannel + i, inputs[i].value);
}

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
  return !strcmp(p.group, "INDI") && strcmp(p.name, "indi_pitch_up_deg") &&
      strcmp(p.name, "indi_pitch_down_deg");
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
  Input inputs[Count];
  captureInputs(inputs);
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
    // Equal endpoints are intentional when the station binds a target at its current value.
    if (!ParameterRecord::parseValue(table[index], fields[1], low) ||
        !ParameterRecord::parseValue(table[index], fields[2], high)) return "RANGE";
    b = {keyFor(name), static_cast<float>(low), static_cast<float>(high), static_cast<int32_t>(n)};
    if (!validLevels(table[index], b)) return "RANGE";
    if (!b.key) return "CONFLICT";
    for (size_t i = 0; i < count; ++i)
      if (i != index && eligible(table[i]) && keyFor(table[i].name) == b.key) return "CONFLICT";
    for (unsigned j = 0; j < slot; ++j)
      if (result[j].key == b.key) return "CONFLICT";

    // Commit a valid receiver position and the binding in the same SD transaction.
    if (inputs[slot].valid)
      snapshot[index] = mappedValue(table[index], b, inputs[slot].value);
  }
  return nullptr;
}

void resolve(const FlightParameter *table, size_t count, bool fromCan) {
  for (unsigned i = 0; i < Count; ++i) {
    auto &ch = channels[i];
    const auto previous = ch;
    ch = {};
    const auto &b = bindings[i];
    if (!b.key || !supported(i)) continue;
    unsigned matches = 0;
    for (const auto &binding : bindings) matches += binding.key == b.key;
    if (matches != 1) continue;
    const FlightParameter *match = nullptr;
    for (size_t j = 0; j < count; ++j) {
      if (!eligible(table[j]) || keyFor(table[j].name) != b.key) continue;
      if (match) { match = nullptr; break; }
      match = &table[j];
    }
    if (!match || !validLevels(*match, b) || !validParameterValue(*match, b.low) ||
        !validParameterValue(*match, b.high)) continue;
    ch.target = match;
    if (!fromCan) continue;
    // A CAN mapping is a setting, not a local knob movement. Preserve other
    // channels and wait for a new input before driving a newly bound target.
    if (previous.target == match) {
      ch = previous;
    } else {
      SharedStateGuard guard;
      ch.active = readTuningChannel(FirstChannel + i, ch.previous);
      processed[i] = {ch.previous, ch.active};
    }
  }
}

void clearActivity() {
  for (auto &ch : channels) ch.active = false;
}

bool update() {
  Input inputs[Count];
  captureInputs(inputs);
  bool apply[Count]{};
  float values[Count]{};
  bool changed = false;
  for (unsigned i = 0; i < Count; ++i) {
    auto &ch = channels[i];
    if (!ch.target) continue;
    const float input = inputs[i].value;
    if (!inputs[i].valid) {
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
    if (!validParameterValue(*ch.target, value)) continue;
    ch.previous = input;
    ch.active = true;
    values[i] = value;
    apply[i] = ch.target->read() != value;
    changed |= apply[i];
  }

  // resolve 只允许立即生效、独立可调的 SD 字段。Parameters 一次提交整帧。
  SharedStateGuard guard;
  for (unsigned i = 0; i < Count; ++i) {
    if (apply[i]) {
      const auto &target = *channels[i].target;
      target.writeRuntime(values[i]);
#if !COFLY_BUILD_HIL && COFLY_AIRCRAFT_COUNT == 3
      ParameterSync::local.queue(target);
#endif
    }
    processed[i] = inputs[i];
  }
  return changed;
}

static Status captureStatus() {
  Status status{};
  for (unsigned i = 0; i < Count; ++i) {
    const auto &ch = channels[i];
    status.slots[i] = {bindings[i], ch.target ? ch.target->name : nullptr,
                       ch.target ? ch.target->read() : 0, ch.active};
  }
  status.sdSave = ParameterSD::saveEnabled;
  return status;
}

static Status published;
// 比较 Parameters 实际消费的通道。若等待期间又收到新帧，按最新值重新判断。
bool inputChanged() {
  SharedStateGuard guard;
  for (unsigned i = 0; i < Count; ++i) {
    if (!published.slots[i].name) continue;
    float input = 0;
    const bool valid = readTuningChannel(FirstChannel + i, input);
    if (valid != processed[i].valid || (valid && input != processed[i].value)) return true;
  }
  return false;
}

void publishStatus() {
  const Status status = captureStatus();
  SharedStateGuard guard;
  published = status;
}

Status readStatus() {
#if COFLY_BUILD_HIL
  return captureStatus(); // The HIL session owns both configuration and observation.
#else
  SharedStateGuard guard;
  return published;
#endif
}

void Status::Slot::describe(char *text, size_t capacity) const {
  if (!name) {
    snprintf(text, capacity, "%s", binding.key ? "INVALID" : "OFF");
    return;
  }
  snprintf(text, capacity, "%s,%.9g,%.9g,%.9g,%u", name,
           binding.low, binding.high, value, unsigned(active));
}
} // namespace RadioTuning
