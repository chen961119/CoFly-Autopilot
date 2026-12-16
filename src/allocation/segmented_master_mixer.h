#pragma once
#include "allocation/common_master_mixer.h"
#include "control/control_types.h"

// 各段只贡献给两端机身的副翼，分段数据无效时返回全零。
RollAllocation mixSegmentedRoll(const SegmentedRollControlOutput &segments);
