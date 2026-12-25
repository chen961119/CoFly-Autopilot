#pragma once
#include <stdint.h>

constexpr uint32_t MixerPeriodUs = 1000;

struct FlightTimingStats {
  uint32_t cycles, missedReleases, maxPeriodUs, maxExecutionUs;
  uint32_t maxImuToPwmUs, lastImuToPwmUs;
  uint32_t intervalsAtLeast2ms, executionsOver1ms;
  uint64_t totalPeriodUs;
};
FlightTimingStats flightTimingStats();
void finishFlightCycle(uint32_t imuToPwmUs, uint32_t executionUs, uint32_t missed);

constexpr int CONTROL_LOOP_RATE_HZ = 500;

// Mixer 周期使用 current_time 和 dt，各控制器按各自消费的 IMU 时间计算间隔。
extern float dt;
extern unsigned long current_time;

void updateFlightClock();

// 使用 current_time 忙等到本轮达到目标周期；freq 单位为 Hz。
// 若本轮已超时则立即返回，无法补偿超时。
void loopRate(int freq);
