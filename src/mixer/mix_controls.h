#pragma once
#include "control/control_sample.h"

// 混控后的本机和从机作动器指令。
extern ControlCycleOutput commands;

// 实飞 Mixer 传入上次已输出的版本。仿真和回放可重复读取同一份结果。
bool mixLatestControls(ControlSample &input, const uint32_t *lastRevision = nullptr);
