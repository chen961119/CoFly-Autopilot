#pragma once

#include <stdint.h>
#include "config/flight_config.h"
#include "config/hil_config.h"

#if USE_GPS_M8N && !COFLY_BUILD_HIL
namespace Gps {
// CUAV NEO V2 标准版。先试 M8N 出厂速率，再兼容已由其他飞控配置过的接收机。
inline constexpr uint32_t probeBauds[] = {9600, 38400, 115200, 57600, 19200, 230400, 460800, 921600};
constexpr uint32_t initialBaud = probeBauds[0];
constexpr uint32_t timeoutMs = 1200; // 允许冷启动时尚未配置的 1 Hz 输出

// 一个接收机历元。经纬度保留 UBX 原始整数，避免 float 损失米级精度。
// 米、秒、弧度，NED 向下为正。course 是地面运动方向，不是机头航向。
struct Fix {
  uint32_t towMs, utcDate, utcHms;
  int32_t nano, latE7, lonE7;
  float hMsl, velocity[3], groundSpeed, course;
  float hAcc, vAcc, sAcc, courseAcc, pdop;
  uint8_t fixType, satellites;
  bool fixOk, utcValid, courseValid;
};

struct Sample {
  Fix raw;
  float velocity[3], hMsl, groundSpeed; // 最近一次合格解的滤波结果
  uint32_t receivedMs, lastValidMs;
  bool online, valid;
};

struct Diagnostics {
  uint32_t baud = initialBaud;
  uint32_t frames, checksumErrors, outOfOrder, uartErrors, configErrors;
  bool configured;
};

Sample read(Diagnostics *diagnostics = nullptr);
// 只由 GPS 任务调用。DMA 的 IDLE 和进度事件都可以切在帧中间。
void receive(const uint8_t *data, unsigned size, uint32_t ms, bool damaged);
uint32_t service(); // 下一次配置、重试或断流检查的等待时间（ms）
} // namespace Gps
#endif
