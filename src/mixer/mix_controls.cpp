#include "mixer/mix_controls.h"
#include "control/control_snapshots.h"
#include "mixer/command_generation.h"
#include "flight_mode_manager/control_modes.h"
#include "mixer/command_fusion.h"
#include "mixer/common_master_mixer.h"
#include "mixer/slave_mixer.h"
#include "config/aircraft_config.h"

ControlCycleOutput commands{};

bool mixLatestControls(ControlSample &input, const uint32_t *lastRevision) {
  if (!ControlSnapshots::readForMixer(input, lastRevision)) return false;
  latchControlIntent(input);
  commands = {};
  if (aircraftId() == 1) {
    mixMasterCommands();
    generateSlaveCommand();
  } else {
    mixSlaveCommands();
    fuseSlaveCommands();
  }
  return true;
}
