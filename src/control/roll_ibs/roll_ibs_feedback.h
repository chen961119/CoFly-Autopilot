#pragma once
#include "control/control_sample.h"
#include "control/roll_common/roll_feedback.h"
#include <cmath>

// 从机本地计算欧拉角速率中的耦合项，不在主机对量化后的角度求导。
inline float rollKinematicCoupling(const float *attitude, const float *omega) {
  return tanf(attitude[1]) * (sinf(attitude[0]) * omega[1] + cosf(attitude[0]) * omega[2]);
}

class RollIbsFeedback {
public:
  bool read(const ControlSample &input, const RollFeedback &roll, bool reset, RollIbsControlOutput &out);
  float coupling[2]{};

private:
  float filtered[2]{};
};
