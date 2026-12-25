#pragma once

// 滚转、俯仰和构型先限制误差积分，再乘 Ki。切换和 Ki 关闭共用同一清零入口。
class ErrorIntegral {
public:
  float update(float error, float dt, float ki, float limit, bool first) {
    if (first || ki == 0.0f) {
      if (sum != 0.0f) sum = 0.0f;
      return 0.0f;
    }
    const float next = sum + error * dt;
    sum = next < -limit ? -limit : (next > limit ? limit : next);
    return ki * sum;
  }

private:
  float sum = 0.0f;
};
