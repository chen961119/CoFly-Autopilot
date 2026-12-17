#pragma once
#include "parameters/parameter_registry.h"

namespace RadioTuning {
struct Binding {
  int32_t key;
  float low, high;
  int32_t levels; // 0: native behavior. Otherwise includes both endpoints.
};
constexpr int32_t MaxLevels = 65535;
constexpr unsigned FirstChannel = 6;
constexpr unsigned Count = 3;
extern Binding bindings[Count];

const char *parseBindings(const FlightParameter *table, size_t count, char *const *fields,
                          Binding *result, char *const *levels = nullptr);
void resolve(const FlightParameter *table, size_t count);
void update();
void clearActivity();
void describe(unsigned slot, char *text, size_t capacity);
} // namespace RadioTuning
