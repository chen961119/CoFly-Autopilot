#include "control/slave_controller.h"
#include "allocation/slave_mixer.h"
#include "allocation/command_fusion.h"

void mixSlaveControl() {
  mixSlaveCommands();
  fuseSlaveCommands();
}
