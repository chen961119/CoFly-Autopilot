#pragma once

// SimLib/Tracking Differentiator. 输出拍首状态，再按 fhan 更新下一拍。
class TrackingDifferentiator {
public:
  struct Reference { float value, derivative; };
  float value() const { return state.value; }
  void reset(float initial, float slope = 0) { state = {initial, slope}; }
  // filterTime 只决定 fhan 的预测步长。默认按实际采样周期计算。
  Reference step(float command, float trackingRate, float dt, float filterTime = 0.0f);

private:
  Reference state{};
};
