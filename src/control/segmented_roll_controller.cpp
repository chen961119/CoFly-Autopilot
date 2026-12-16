#include "control/segmented_roll_controller.h"

#include "config/aircraft_config.h"
#include "control/control_output.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "math/math_constants.h"
#include "parameters/control_parameters.h"
#include "sensors/sensor_processing.h"
#include "system/flight_clock.h"
#include <cmath>
#include <cstring>

namespace {
using namespace ControlParameters;
bool finiteFloat(float x) {
  uint32_t bits;
  // 发布构建启用 -ffast-math。
  memcpy(&bits, &x, sizeof(bits));
  return (bits & 0x7f800000u) != 0x7f800000u;
}

float wrapAngle(float x) {
  return remainderf(x, 2.0f * PI);
}

// 把相邻机身目标角差逐段累加，减去圆均值，使不对称编队也保持给定的整机滚转。
void segmentTargets(const ControlTargets &targets, SegmentedRollControlOutput &out) {
  if (configurationControlScale == 0.0f) {
    for (int s = 0; s < aircraftCount() - 1; ++s) out.angleTarget[s] = targets.roll;
    return;
  }
  float offset[CONTROL_AIRCRAFT_SLOTS + 1]{};
  float sumSin = 0, sumCos = 1;
  for (int i = 1; i < aircraftCount(); ++i) {
    offset[i] = offset[rollSegmentParent(i)] + targets.configuration[i - 1];
    sumSin += sinf(offset[i]);
    sumCos += cosf(offset[i]);
  }
  const float base = targets.roll - atan2f(sumSin, sumCos);
  for (int i = 1; i < aircraftCount(); ++i)
    out.angleTarget[i - 1] = wrapAngle(base + 0.5f * (offset[rollSegmentParent(i)] + offset[i]));
}

} // namespace

void SegmentedRollController::update(const ControlTargets &targets, bool enabled,
                                     bool integralEnabled, bool modeChanged) {
  auto &out = segmentedRollControlOutput;
  out = {};
  out.selected = enabled && !aircraftIsSingle();
  const bool reset = !initialized;
  initialized = false;
  if (!out.selected) return;

  // 过期或无效数据不沿用上一拍的输出和历史，也不回退到同样依赖该数据的整机 PID。
  rollControlOutput = {};
  if (!isSensorDataFresh(true) || !isSensorDataFresh(false) ||
      !finiteFloat(dt) || dt < 1.0e-5f || dt > 0.1f || !finiteFloat(targets.roll)) return;

  const float *const attitude[] = {att, att_B, att_C, att_D, att_E, att_F, att_G};
  const float *const gyro[] = {ang_vel_filtered, ang_vel_B, ang_vel_C, ang_vel_D,
                               ang_vel_E, ang_vel_F, ang_vel_G};
  float sumSin = 0, sumCos = 0, sumRate = 0;
  for (int i = 0; i < aircraftCount(); ++i) {
    if (!finiteFloat(attitude[i][0]) || !finiteFloat(gyro[i][0]) ||
        (i && ControlParameters::configurationControlScale != 0.0f &&
         !finiteFloat(targets.configuration[i - 1]))) return;
    sumSin += sinf(attitude[i][0]);
    sumCos += cosf(attitude[i][0]);
    sumRate += gyro[i][0];
  }
  segmentTargets(targets, out);

  // 各段 PID 直接送分段混控，整机 PID 为零，仅记录等效姿态。
  rollControlOutput.equivalentRollAngle = atan2f(sumSin, sumCos);
  rollControlOutput.equivalentRollRate = sumRate / aircraftCount();
  for (int child = 1; child < aircraftCount(); ++child) {
    const int parent = rollSegmentParent(child), s = child - 1;
    const float phi = attitude[parent][0];
    out.angleMean[s] = wrapAngle(phi + 0.5f * wrapAngle(attitude[child][0] - phi));
    out.rateMean[s] = 0.5f * (gyro[parent][0] + gyro[child][0]);

    auto &pid = channels[s];
    if (reset) pid = {};
    pid.prepare(integralEnabled, modeChanged || reset);
    const auto result = pid.updateMeasured(out.angleTarget[s], out.angleMean[s], out.rateMean[s]);
    if (!finiteFloat(result.pidOutput)) {
      out = {};
      out.selected = true;
      return;
    }
    out.rateTarget[s] = result.rateTarget;
    out.pidOutputs[s] = result.pidOutput;
  }
  out.valid = true;
  initialized = true;
}
