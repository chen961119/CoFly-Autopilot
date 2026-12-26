#include "tasks/flight_tasks.h"
#include "control/control_pipeline.h"
#include "control/control_snapshots.h"

// 新 IMU 数据触发。所有轴使用同一份输入，计算结束后一次发布。
bool FlightTasks::control(uint32_t work) {
  ControlSnapshots::Inputs in;
  if (!ControlSnapshots::take(work, in)) return false;

  ControlSnapshots::Outputs out{};
  computeControl(work, in, out);
  return ControlSnapshots::publish(out);
}
