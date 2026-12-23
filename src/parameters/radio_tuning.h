#pragma once
#include "parameters/parameter_registry.h"

namespace RadioTuning {
struct Binding {
  int32_t key;
  float low, high;
  int32_t levels; // 0: native behavior. Otherwise includes both endpoints.
};
constexpr int32_t MaxLevels = 65535;
constexpr unsigned FirstChannel = 5;
constexpr unsigned Count = 4;
extern Binding bindings[Count];

// Validate all channels and stage their current values in the pending snapshot.
const char *stageBindings(const FlightParameter *table, size_t count, char *const *fields,
                          Binding *result, char *const *levels, double *snapshot);
void resolve(const FlightParameter *table, size_t count);
void update();
void clearActivity();
void describe(unsigned slot, char *text, size_t capacity);
} // namespace RadioTuning
