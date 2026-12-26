#pragma once

#include "mixer/actuators/actuator_pwm_limits.h"
#include "parameters/parameter_indices.h"
#include "parameters/parameter_registry.h"

// Validate a complete candidate snapshot, after all SD records or a USB edit
// have been collected. Checking live values while loading would depend on row order.
inline bool validActuatorPwmChannel(const FlightParameter *table, size_t count,
                                    const double *values, const ActuatorParameterIndices &a) {
  const size_t low = a.minimum, high = a.maximum, center = a.trim, mode = a.mode;
  if (low >= count || high >= count ||
      !validParameterValue(table[low], values[low]) ||
      !validParameterValue(table[high], values[high]) ||
      !validActuatorPwmLimits(static_cast<int>(values[low]), static_cast<int>(values[high])))
    return false;
  if (center >= count || mode >= count ||
      !validParameterValue(table[center], values[center]) ||
      !validParameterValue(table[mode], values[mode]))
    return false;
  return values[mode] != 0 || (values[center] >= values[low] && values[center] <= values[high]);
}

inline bool validActuatorPwmParameters(const FlightParameter *table, size_t count,
                                       const double *values,
                                       const ActuatorParameterIndices (&indices)[5]) {
  for (const auto &a : indices)
    if (!validActuatorPwmChannel(table, count, values, a)) return false;
  return true;
}
