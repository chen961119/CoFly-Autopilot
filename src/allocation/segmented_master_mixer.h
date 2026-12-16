#pragma once
#include "control/control_types.h"

// 多机增稳分段模式的主机混控入口。每段 PID 只驱动该段两端机身的副翼。
void mixSegmentedMasterCommands(const SegmentedRollControlOutput &segments);
