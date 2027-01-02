#pragma once
#include "math/low_pass.h"
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

constexpr uint32_t AirspeedSamplePeriodUs = 5000u;   // 200 Hz，采集并滤波
constexpr uint32_t AirspeedPublishPeriodUs = 20000u; // 50 Hz，唤醒空速控制器
static_assert(AirspeedPublishPeriodUs % AirspeedSamplePeriodUs == 0, "Publish only on sampling slots");
constexpr uint32_t AirspeedTimeoutUs = 100000u;  // 采集任务中断或输入时间戳过旧
constexpr uint32_t AirspeedMissingUs = 1000000u; // 正常轮询，但驱动始终没有新测量

// 发布版开启 -ffast-math，不能依赖 isfinite。
inline bool finiteAirspeedValue(float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7f800000u) != 0x7f800000u;
}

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

// 实飞先保留带符号差压。仿真输入仍为 m/s，换算到同一物理量后共用滤波。
struct DifferentialPressureReading {
  uint32_t timeUs;
  float pa;
  bool valid;
  bool missed = false; // 已校零，驱动拒收了本次读数
};
constexpr float HalfAirDensity = 1.225f * 0.5f;
constexpr float MaxAirspeedPressurePa = HalfAirDensity * 100.f * 100.f;
inline float airspeedFromPressure(float pa) {
  return pa > 0.f ? sqrtf(pa / HalfAirDensity) : 0.f;
}

struct AirspeedReading {
  uint32_t timeUs;
  float value;
  bool valid;
};

// timeUs 保留实际测量时刻。intervalUs 只计本发布周期，不补算缺样期间的积分。
struct AirspeedSample {
  uint32_t timeUs;
  float value;
  bool valid;
  uint32_t intervalUs;
  bool held = false;
  bool flat2s = false; // 仅供诊断，地面静置时也可能为真
};

// 实飞由 AirspeedSensor 独占。HIL/SIL 每个会话从空状态开始，使用仿真时钟。
class AirspeedFilter {
public:
  void update(const AirspeedReading &raw, uint32_t nowUs, float cutoffHz) {
    const bool valid = raw.valid && finiteAirspeedValue(raw.value) && raw.value >= 0 && raw.value <= 100;
    const float pa = valid ? HalfAirDensity * raw.value * raw.value : 0.f;
    updatePressure({raw.timeUs, pa, valid}, nowUs, cutoffHz);
  }

  void updatePressure(const DifferentialPressureReading &raw, uint32_t nowUs, float cutoffHz) {
    const uint32_t elapsed = raw.timeUs - lastUs;
    lastUs = raw.timeUs;
    if (!finiteAirspeedValue(cutoffHz) || cutoffHz < 0 || cutoffHz > 20 ||
        nowUs - raw.timeUs > AirspeedTimeoutUs || (initialized && !elapsed)) {
      reset();
      return;
    }
    if (elapsed > AirspeedTimeoutUs || raw.timeUs - lastGoodUs > AirspeedMissingUs) reset();
    if (raw.missed) return; // 跳过坏帧，窗口里已有的有效差压仍可用。
    if (!raw.valid || !finiteAirspeedValue(raw.pa) ||
        raw.pa < -MaxAirspeedPressurePa || raw.pa > MaxAirspeedPressurePa) {
      reset();
      return;
    }
    lastGoodUs = raw.timeUs;
    filteredPa = filterControlValue(raw.pa, filteredPa, cutoffHz, elapsed * 1.e-6f, !initialized);
    // 0 Hz 旁路时只发布最新值，其余情况对本窗口的低通差压取均值。
    if (cutoffHz == 0) clearWindow();
    sumPa += filteredPa;
    ++count;
    initialized = true;
  }

  AirspeedSample publish() {
    const uint32_t elapsed = lastUs - lastPublishedUs;
    lastPublishedUs = lastUs;
    if (!initialized) return {lastUs, 0.f, false, 0};
    if (!count) {
      if (!elapsed || !continuous) return {lastUs, 0.f, false, 0};
      return {lastGoodUs, lastSpeed, true, 0, true, flat2s};
    }
    const uint32_t interval = continuous && elapsed <= AirspeedTimeoutUs ? elapsed : 0;
    lastSpeed = airspeedFromPressure(sumPa / count);
    if (!continuous || fabsf(lastSpeed - referenceSpeed) > FLT_EPSILON) {
      referenceSpeed = lastSpeed;
      unchangedSinceUs = lastGoodUs;
    }
    flat2s = lastGoodUs - unchangedSinceUs > 2000000u;
    continuous = true;
    clearWindow();
    return {lastGoodUs, lastSpeed, true, interval, false, flat2s};
  }

private:
  void clearWindow() {
    sumPa = 0;
    count = 0;
  }
  void reset() {
    initialized = continuous = false;
    clearWindow();
  }
  uint32_t lastUs = 0, lastGoodUs = 0, lastPublishedUs = 0;
  uint32_t unchangedSinceUs = 0;
  float lastSpeed = 0, referenceSpeed = 0;
  bool flat2s = false;
  float filteredPa = 0, sumPa = 0;
  unsigned count = 0;
  bool initialized = false, continuous = false;
};
