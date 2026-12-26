#pragma once
#include "config/aircraft_config.h"

enum class MixerStrategy { One, Two, Three };

// 两种滚转分配都返回 A、B、C… 各机的副翼贡献，下偏为正。
struct RollAllocation {
  struct Ailerons {
    double left, right; // 与构型项合成后再写入 float 舵令。
  };
  Ailerons aircraft[aircraftCount()]{};
};

// 主机与单机共用入口，每周期仅选择一种滚转分配方式。
void mixMasterCommands();
