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
void resolve(const FlightParameter *table, size_t count, bool fromCan = false);
// Parameters 专用。返回本批次是否修改了需要延迟保存的 SD 参数。
bool update();
void clearActivity();
// One coherent copy for telemetry, including the values of the mapped parameters.
struct Status {
  struct Slot {
    Binding binding;
    const char *name; // registry names have static lifetime
    double value;
    bool active;
    void describe(char *text, size_t capacity) const;
  } slots[Count];
  int32_t sdSave;
};
void publishStatus();
bool inputChanged();
Status readStatus();
} // namespace RadioTuning
