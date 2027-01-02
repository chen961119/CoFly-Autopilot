#pragma once

#include "parameters/parameter_registry.h"

// The boot task loads snapshots. Runtime saves execute on the storage owner.
namespace ParameterSD {
// EEPROM flag gates parameter writes only. Loading and flight logging are independent.
extern int32_t saveEnabled;
struct MigrationStats {
  size_t matched;
  size_t defaultsUsed;
  size_t skipped;
};

using ValueValidator = bool (*)(size_t index, double value);

void initialize(bool ready, const FlightParameter *parameters, size_t count, const double *defaults,
                ValueValidator validator);
// Primary first, backup on failure. Restores missing values from defaults.
bool load(double *values, bool &needsMigration, MigrationStats &stats);
// Preserve a validated previous snapshot before replacing the primary.
bool save(const double *values, bool preserveStoredFile = false);
bool hasRecord(size_t index);
#if !COFLY_BUILD_HIL && COFLY_AIRCRAFT_COUNT == 3
// Run on Storage after the local registry and actual values are initialized.
void loadSync();
#endif
} // namespace ParameterSD
