#pragma once
#include "control/control_types.h"

// 第 3 层：仅主机/单机运行；多机滚转可选整机或分段 PID，构型闭环独立开关。
void runMasterController();
