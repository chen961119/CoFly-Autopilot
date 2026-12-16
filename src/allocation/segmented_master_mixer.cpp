#include "allocation/segmented_master_mixer.h"
#include "allocation/master_mixer.h"
#include "config/aircraft_config.h"
#include "control/control_pipeline.h"

namespace {
// 策略 1 的原滚转系数按机身 A、B、C、D、E、F、G 排列，舵面下偏为正。
struct RollGain {
  float left, right;
  constexpr float common() const { return 0.5f * (left + right); }
  constexpr float differential() const { return 0.5f * (left - right); }
};

template <unsigned N>
void mixSegmentEndpoints(const SegmentedRollControlOutput &segments,
                         const RollGain (&gain)[N], float scale) {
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

    auto &outer = commands.slaves[child - 1];
    auto &inner = parent == 0 ? commands.local : commands.slaves[parent - 1];
    outer.aileron1 += (common + outerDiff) * u;
    outer.aileron2 += (common - outerDiff) * u;
    inner.aileron1 += (-common + innerDiff) * u;
    inner.aileron2 += (-common - innerDiff) * u;
  }
}
} // namespace

void mixSegmentedMasterCommands(const SegmentedRollControlOutput &segments) {
  // 分段控制器将整机 PID 输出保持为零。复用其余通道、构型、交联、阻尼和刹车。
  mixMasterCommands();
  if (!segments.valid) return;

  switch (aircraftCount()) {
    case 3: {
      // BA 的 L 驱动 B、A，AC 的 R 驱动 A、C。两段对 A 的贡献逐片相加。
      static constexpr RollGain gain[] = {
          {0.1f, -0.1f}, {1.016f, 0.593f}, {-0.593f, -1.016f}};
      mixSegmentEndpoints(segments, gain, 1.0f);
      break;
    }
    case 4: {
      static constexpr RollGain gain[] = {
          {-0.13f, -0.28f}, {0.28f, 0.13f}, {-0.74f, -1.0f}, {1.0f, 0.74f}};
      mixSegmentEndpoints(segments, gain, 1.5f);
      break;
    }
    case 5: {
      static constexpr RollGain gain[] = {
          {0.15f, -0.15f}, {0.417f, 0.33f}, {-0.33f, -0.417f},
          {1.0f, 0.75f}, {-0.75f, -1.0f}};
      mixSegmentEndpoints(segments, gain, 1.2f);
      break;
    }
    case 7: {
      static constexpr RollGain gain[] = {
          {0.1f, -0.1f}, {0.4f, 0.23f}, {-0.23f, -0.4f}, {0.72f, 0.55f},
          {-0.55f, -0.72f}, {1.0f, 0.87f}, {-0.87f, -1.0f}};
      mixSegmentEndpoints(segments, gain, 1.8f);
      break;
    }
  }
}
