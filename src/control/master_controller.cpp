#include "control/master_controller.h"
#include "control/control_output.h"
#include "control/roll_feedback.h"
#include "control/command_generation.h"
#include "control/controller_instances.h"
#include "control/control_modes.h"
#include "config/aircraft_config.h"
#include "parameters/control_parameters.h"
#include "sensors/sensor_processing.h"
#include "system/flight_lock.h"

void runMasterController()
{
  auto &controllers = controlControllers();
  const bool integralEnabled = ControlParameters::integralControlEnabled != 0;

  const bool stabilized = isStabilizedMode(currentFlightMode);
  const bool useSegmentedRoll = stabilized && !aircraftIsSingle() && ControlParameters::roll_controller == 1;
  const bool useEquivalentRoll = stabilized && !useSegmentedRoll;
  const bool rollChanged = useSegmentedRoll != segmentedRollControlOutput.selected;

  controllers.equivalentRoll.prepare(integralEnabled, controlModeChanged, rollChanged);
  controllers.yawRate.prepare(controlModeChanged);
  controllers.configuration.prepare(integralEnabled);
  controllers.pitchPid.prepare(integralEnabled, controlModeChanged);
  controllers.pitchIndi.prepare(targets.pitch, controlModeChanged);

  controllers.rollDamping.update();
  const auto rollFeedback = readRollFeedback();
  controllers.equivalentRoll.update(targets.roll, useEquivalentRoll, rollFeedback);
  controllers.segmentedRoll.update(targets.segmentedRoll, useSegmentedRoll, integralEnabled,
                                   controlModeChanged || rollChanged, rollFeedback);
  controllers.yawRate.update(targets.yawRate, targets.roll, targets.pitch, stabilized);
  controllers.throttle.update(targets.throttle, airspeed, airspeedValid(), stabilized, integralEnabled);
  controllers.pitchPid.update(targets.pitch, stabilized && activePitchController == PitchController::PID);
  controllers.pitchIndi.update(targets.pitch, stabilized && activePitchController == PitchController::INDI);
  controllers.configuration.update(targets.configuration);
}
