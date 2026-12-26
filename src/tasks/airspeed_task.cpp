#include "tasks/flight_tasks.h"
#include "control/control_snapshots.h"
#include "control/controller_instances.h"

// 空速采样触发，只发布油门。若模式或油门来源已变化则忽略这一轮结果。
bool FlightTasks::airspeed(const AirspeedSample &sample) {
  const auto input = ControlSnapshots::readThrottle();
  const auto result = controlControllers().throttle.update(
      input.target, input.automatic, input.epoch, sample);
  return ControlSnapshots::publishThrottle(input.epoch, result);
}
