#include "control/master_controller.h"
#include "control/control_output.h"
#include "control/command_generation.h"
#include "control/controller_instances.h"
#include "control/control_modes.h"
#include "config/aircraft_config.h"
#include "parameters/control_parameters.h"
#include "sensors/sensor_processing.h"
#include "system/flight_clock.h"
#include "system/flight_lock.h"

void runMasterController()
{
  auto &controllers = controlControllers();
  const bool integralEnabled = ControlParameters::integralControlEnabled != 0;
  controllers.rollDamping.update();
  const bool stabilized = isStabilizedMode(currentFlightMode);
  const bool useSegments = stabilized && !aircraftIsSingle() && ControlParameters::roll_controller == 1;
  const bool rollChanged = useSegments != segmentedRollControlOutput.selected;
  if (rollChanged) controllers.roll = {};
  controllers.roll.prepare(integralEnabled, controlModeChanged || rollChanged);
  controllers.yawRate.prepare(controlModeChanged);
  controllers.configuration.prepare(integralEnabled);
  controllers.pitchPid.prepare(integralEnabled, controlModeChanged);
  if (controlModeChanged) controllers.pitchIndi.reset(targets.pitch);

  controllers.segmentedRoll.update(targets, useSegments, integralEnabled, controlModeChanged || rollChanged);
  if (!useSegments) controllers.roll.update(targets.roll, stabilized);
  controllers.yawRate.update(targets.yawRate, targets.roll, targets.pitch, stabilized);
  controllers.throttle.update(targets.throttle, airspeed, airspeedValid(),
                              stabilized, integralEnabled, dt);
  controllers.pitchPid.update(targets.pitch, stabilized && activePitchController == PitchController::PID);
  controllers.pitchIndi.update(targets.pitch, stabilized && activePitchController == PitchController::INDI);
  controllers.configuration.update(targets.configuration);
}
