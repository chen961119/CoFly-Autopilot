#pragma once
#include "parameters/parameter_registry.h"

// The RAM owner marks changes and consumes completions. Storage alone
// schedules retries, takes immutable snapshots and touches the media.
namespace ParameterStore {
enum class Result { None, Saved, Failed, MigrationPending };
// A full snapshot also covers earlier edits coalesced into that write.
struct WriteVersion {
  ParameterStorage medium;
  uint32_t revision;
};
WriteVersion currentVersion(ParameterStorage medium);
bool saved(WriteVersion target);
void initialize(const FlightParameter *registry, size_t count, const double *hilValues = nullptr);
void changed(ParameterStorage medium);
bool dirty(ParameterStorage medium);
Result takeResult(ParameterStorage medium);
bool flush(); // explicit reboot barrier
bool commitSD(const double *values); // verified before a locked transaction updates RAM
bool migrateSD(const double *values);
uint32_t nextDelayMs(); // UINT32_MAX means no deadline
void service();
} // namespace ParameterStore
