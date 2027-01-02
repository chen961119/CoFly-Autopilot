#pragma once
#include "mixer/common_master_mixer.h"

// 等效增稳在这里合成整机滚转和构型修正。手动只使用原滚转分配。
RollAllocation mixEquivalentRoll(bool manual, MixerStrategy strategy);
