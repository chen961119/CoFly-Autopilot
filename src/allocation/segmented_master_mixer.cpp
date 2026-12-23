#include "allocation/segmented_master_mixer.h"
#include "config/aircraft_config.h"

namespace {
// 策略 1 的原滚转系数按机身 A、B、C、D、E、F、G 排列，舵面下偏为正。
struct RollGain {
  float left, right;
  constexpr float common() const { return 0.5f * (left + right); }
  constexpr float differential() const { return 0.5f * (left - right); }
};

template <unsigned N>
RollAllocation mixSegmentEndpoints(const SegmentedRollControlOutput &segments,
                                   const RollGain (&gain)[N], float scale) {
  RollAllocation result{};
  // child=1..N-1 依次对应 BA、AC、DB、CE、FD、EG。每段只写两端的四片舵。
  for (unsigned child = 1; child < N; ++child) {
    const unsigned parent = rollSegmentParent(child);
    const float u = scale * segments.pidOutputs[child - 1];

    // 同一侧由内到外每隔两个编号。累加原系数，使各段同指令时恢复原分配。
    // 两端的同向贡献等大反向。每架机的原差动贡献由相邻区段平分。
    float common = 0;
    for (unsigned i = child; i < N; i += 2) common += gain[i].common();
    const float outerDiff = gain[child].differential() * (child + 2 < N ? 0.5f : 1.0f);
    const float innerDiff = 0.5f * gain[parent].differential();

    auto &outer = result.aircraft[child];
    auto &inner = result.aircraft[parent];
    outer.left  += (common + outerDiff) * u;
    outer.right += (common - outerDiff) * u;
    inner.left  += (-common + innerDiff) * u;
    inner.right += (-common - innerDiff) * u;
  }
  return result;
}
} // namespace

RollAllocation mixSegmentedRoll(const SegmentedRollControlOutput &segments) {
  if (!segments.valid) return {};

  switch (aircraftCount()) {
    case 3: {
      // BA 的 L 驱动 B、A，AC 的 R 驱动 A、C。两段对 A 的贡献逐片相加。
      static constexpr RollGain gain[] = {
          {0.1f, -0.1f}, {1.016f, 0.593f}, {-0.593f, -1.016f}};
      return mixSegmentEndpoints(segments, gain, 1.0f);
    }
    case 5: {
      static constexpr RollGain gain[] = {
          {0.15f, -0.15f}, {0.417f, 0.33f}, {-0.33f, -0.417f},
          {1.0f, 0.75f}, {-0.75f, -1.0f}};
      return mixSegmentEndpoints(segments, gain, 1.2f);
    }
    case 7: {
      static constexpr RollGain gain[] = {
          {0.1f, -0.1f}, {0.4f, 0.23f}, {-0.23f, -0.4f}, {0.72f, 0.55f},
          {-0.55f, -0.72f}, {1.0f, 0.87f}, {-0.87f, -1.0f}};
      return mixSegmentEndpoints(segments, gain, 1.8f);
    }
  }
  return {};
}
