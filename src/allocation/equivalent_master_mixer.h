#pragma once
#include "allocation/common_master_mixer.h"

// 返回副翼滚转项，同时按原策略写入滚转差动油门和升降舵前馈。
RollAllocation mixEquivalentRoll(bool manual, MixerStrategy strategy);
