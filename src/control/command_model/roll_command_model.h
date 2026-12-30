#pragma once
#include "control/command_model/tracking_differentiator.h"

// 每个翼段持有独立的角度和虚拟角速度指令模型。
class RollCommandModel {
public:
  void reset(float phi, float p) {
    angle.reset(phi);
    rate.reset(p);
  }
  TrackingDifferentiator::Reference angleReference(float target, float dt);
  TrackingDifferentiator::Reference rateReference(float target, float dt);

private:
  TrackingDifferentiator angle, rate;
};
