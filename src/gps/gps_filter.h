#pragma once

#include "gps/gps.h"

#if USE_GPS_M8N && !COFLY_BUILD_HIL
namespace Gps {
class Filter {
public:
  // false 表示历元重复、倒退或超出周内范围，不刷新接收时间。
  bool update(const Fix &fix, uint32_t ms);
  void expire(uint32_t ms);
  const Sample &sample() const { return state; }

private:
  bool seen = false;
  Sample state{};
};
} // namespace Gps
#endif
