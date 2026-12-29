#include "gps/gps_filter.h"

#if USE_GPS_M8N && !COFLY_BUILD_HIL
#include "math/low_pass.h"
#include <cmath>

namespace Gps {
namespace {
constexpr uint32_t weekMs = 604800000;
constexpr float velocityCutoffHz = 1.0f / (2 * PI * 0.20f);
constexpr float heightCutoffHz = 1.0f / (2 * PI * 1.00f);
// 参考 PX4 v1.16 的逐历元 GNSS 质量检查。这里只为观测数据分级，不作为解锁条件。
bool usable(const Fix &f) {
  return f.fixOk && (f.fixType == 3 || f.fixType == 4) &&
         f.latE7 >= -900000000 && f.latE7 <= 900000000 &&
         f.lonE7 >= -1800000000 && f.lonE7 <= 1800000000 &&
         f.satellites >= 6 && f.pdop > 0 && f.pdop < 2.5f &&
         f.hAcc < 3.0f && f.vAcc < 5.0f && f.sAcc < 0.5f;
}
} // namespace

void Filter::expire(uint32_t ms) {
  if (state.online && ms - state.receivedMs >= timeoutMs) state.online = state.valid = false;
}

bool Filter::update(const Fix &fix, uint32_t ms) {
  if (fix.towMs >= weekMs) return false;
  expire(ms);
  const uint32_t elapsed = (fix.towMs + weekMs - state.raw.towMs) % weekMs;
  // 即使断流超时，同一个冻结的历元也不能重新变为有效。接收机重启后允许时间回退。
  if ((seen && !elapsed) || (state.online && elapsed > weekMs / 2)) return false;

  const bool restart = !state.valid || elapsed >= timeoutMs;
  const float previousDown = state.raw.velocity[2];
  seen = true;
  state.raw = fix;
  state.online = true;
  state.receivedMs = ms;
  state.valid = usable(fix);
  if (!state.valid) return true; // 保留上次结果；恢复首帧直接初始化，不跨失效区间积分。
  state.lastValidMs = ms;

  // 按接收机测量间隔滤波，同一次 DMA 通知也可能带回多个不同历元。
  // 经纬度原样保留。速度一阶低通，高度先以向下速度预测，再用海拔修正。
  const float dt = restart ? 0.0f : elapsed * 0.001f;
  const float predicted = state.hMsl - 0.5f * dt * (previousDown + fix.velocity[2]);
  state.hMsl = filterControlValue(fix.hMsl, predicted, heightCutoffHz, dt, restart);
  for (unsigned i = 0; i < 3; ++i)
    state.velocity[i] = filterControlValue(fix.velocity[i], state.velocity[i], velocityCutoffHz, dt, restart);
  const float n = state.velocity[0], e = state.velocity[1];
  state.groundSpeed = std::sqrt(n * n + e * e);
  return true;
}
} // namespace Gps
#endif
