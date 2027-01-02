#include "control/control_output.h"
#include "mixer/command_generation.h"
#include "mixer/mix_controls.h"
#include "mixer/ibs_master_mixer.h"
#include "flight_mode_manager/control_modes.h"
#include "config/aircraft_config.h"
#include "parameters/control_parameters.h"

ControlTargets targets{};
SlaveControlTargets slaveTargets[CONTROL_AIRCRAFT_SLOTS]{};
SlaveCommand slaveCommands[CONTROL_AIRCRAFT_SLOTS]{};

// 使用本周期已分配的目标和舵量，叠加从机刹车并整理发送命令。
void generateSlaveCommand() {
  const float brakeOffset = ::brakeEnabled ? ControlParameters::brake_aileron_offset : 0.0f;
  for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
    ActuatorCommand &child = commands.slaves[i];
    if (currentFlightMode == MANUAL_MODE) {
      // child.elevator = commands.local.elevator -
      //     0.5f * (child.aileron1 + child.aileron2) / 2;
      child.elevator = commands.local.elevator;
    }
    child.aileron1 = child.aileron1 + brakeOffset;
    child.aileron2 = child.aileron2 + brakeOffset;
  }
  for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
    slaveCommands[i] = {};
    slaveCommands[i].mode = currentFlightMode;
    slaveCommands[i].pitchController = activePitchController;
    slaveCommands[i].target = slaveTargets[i];
    slaveCommands[i].masterContribution = commands.slaves[i];
    slaveCommands[i].suppressRollDamping = aircraftCount() == 3 && currentFlightMode == STABILIZE_MODE &&
        rollIbsControlOutput.selected && ibsAllocationSettings.suppressLocalDamping;
  }
}
