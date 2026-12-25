#pragma once
#include "control/cascade_pid.h"

// 单路滚转 PID。等效控制器和各分段各持有自己的历史，不直接发布全局输出。
class RollPid {
public:
  struct Result {
    float pidOutput, filteredPidOutput, filteredPidOutputDerivative, rateTarget;
  };

  // 切换模式、切换滚转算法或分段反馈恢复时，重新建立滤波和差分历史。
  void updateAttitude(float rollTarget, float angle, float dt, bool restart);
  Result updateRate(float rate, float dt);

private:
  CascadePid pid;
  float filteredOutput = 0;
  FilteredDerivative outputDerivative;
};
