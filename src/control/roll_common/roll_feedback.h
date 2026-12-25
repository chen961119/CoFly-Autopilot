#pragma once
#include "config/aircraft_config.h"
#include <cstring>

// 每拍只采集一次 A、B、C… 的滚转角和机体 p，两种控制器只读同一份数据。
struct RollFeedback {
  float angle[aircraftCount()]{}; // rad
  float rate[aircraftCount()]{};  // rad/s
  bool valid = false;
};

struct ImuFeedback;
struct AircraftPeerState;
RollFeedback readRollFeedback(const ImuFeedback &imu, const AircraftPeerState &peers);

inline bool finiteRollValue(float value) {
  // 发布构建使用 -ffast-math，直接检查浮点指数。
  uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7f800000u) != 0x7f800000u;
}
