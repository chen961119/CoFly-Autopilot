#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "tasks/flight_tasks.h"
#include "air_sensor/airspeed_sampling.h"
#include "control/control_pipeline.h"
#include "control/control_snapshots.h"
#include "tasks/scheduler.h"

// 200 Hz 采集滤波，50 Hz 发布快照并通知控速任务。失效结果也要发布。
void FlightTasks::airSensor(AirSensorState &sensor, uint32_t elapsedUs, ImuPipelineStats &stats) {
  const bool publish = sensor.schedule.poll(elapsedUs) == AirspeedSchedule::Action::Publish;
  AirspeedSample sample;
  if (!sensor.sample(publish, sample, stats.airspeedReads)) return;
  ControlSnapshots::publishAirspeed(sample);
  notifyControllers(ControlWork::Airspeed);
}
#endif
