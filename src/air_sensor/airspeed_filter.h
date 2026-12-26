#pragma once
#include "math/low_pass.h"
#include <stdint.h>
#include <string.h>

constexpr uint32_t AirspeedSamplePeriodUs = 5000u;   // 200 Hz，采集并滤波
constexpr uint32_t AirspeedPublishPeriodUs = 20000u; // 50 Hz，唤醒空速控制器
static_assert(AirspeedPublishPeriodUs % AirspeedSamplePeriodUs == 0, "Publish only on sampling slots");
constexpr uint32_t AirspeedTimeoutUs = 100000u;

// 按计划时刻调度，首轮立即发布。错过的周期跳过，不补读或补发旧数据。
// 实飞每 5 ms 调用，仿真每步调用，时间从任务或会话启动算起。
class AirspeedSchedule {
public:
  enum class Action { Wait, Filter, Publish };
  Action poll(uint32_t elapsedUs) {
    if (!due(elapsedUs, nextSampleUs, AirspeedSamplePeriodUs)) return Action::Wait;
    return due(elapsedUs, nextPublishUs, AirspeedPublishPeriodUs) ? Action::Publish : Action::Filter;
  }

private:
  static bool due(uint32_t now, uint32_t &next, uint32_t period) {
    if (int32_t(now - next) < 0) return false;
    next += ((now - next) / period + 1u) * period;
    return true;
  }
  uint32_t nextSampleUs = 0, nextPublishUs = 0;
};

struct AirspeedReading {
  uint32_t timeUs;
  float value;
  bool valid; // 校零已完成，传感器本次返回完整新数据。
};

// intervalUs 是相邻发布结果的采样时间差。首拍、无效或中途断样时为零。
struct AirspeedSample {
  uint32_t timeUs;
  float value;
  bool valid;
  uint32_t intervalUs;
};

// 实飞由 AirSensor 独占。HIL/SIL 每个会话从空状态开始，使用仿真时钟。
class AirspeedFilter {
public:
  void update(const AirspeedReading &raw, uint32_t nowUs, float cutoffHz) {
    const uint32_t elapsed = raw.timeUs - lastUs;
    lastUs = raw.timeUs;
    if (!raw.valid || !finiteInput(raw.value) || raw.value < 0 || raw.value > 100 ||
        !finiteInput(cutoffHz) || cutoffHz < 0 || cutoffHz > 20 ||
        nowUs - raw.timeUs > AirspeedTimeoutUs || (initialized && !elapsed)) {
      initialized = continuous = false;
      return;
    }
    const bool first = !initialized || elapsed > AirspeedTimeoutUs;
    if (first) continuous = false;
    filtered = filterControlValue(raw.value, filtered, cutoffHz, elapsed * 1.e-6f, first);
    initialized = true;
  }

  AirspeedSample publish() {
    // 中间任一次无效都中断积分，即使发布前已恢复有效并重新初始化了低通。
    const uint32_t elapsed = lastUs - lastPublishedUs;
    const uint32_t interval = continuous && elapsed <= AirspeedTimeoutUs ? elapsed : 0;
    lastPublishedUs = lastUs;
    continuous = initialized;
    return {lastUs, initialized ? filtered : 0.0f, initialized, interval};
  }

private:
  // -ffast-math 下不能依赖 isfinite。
  static bool finiteInput(float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000u) != 0x7f800000u;
  }
  uint32_t lastUs = 0, lastPublishedUs = 0;
  float filtered = 0;
  bool initialized = false, continuous = false;
};
