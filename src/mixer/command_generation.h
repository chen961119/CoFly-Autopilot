#pragma once
#include "control/control_types.h"

extern ControlTargets targets;
extern SlaveControlTargets slaveTargets[CONTROL_AIRCRAFT_SLOTS];
extern SlaveCommand slaveCommands[CONTROL_AIRCRAFT_SLOTS];
// 将已分配的从机目标和作动器贡献整理为独立发送命令。
void generateSlaveCommand();
