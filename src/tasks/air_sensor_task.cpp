#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "tasks/flight_tasks.h"
#include "air_sensor/airspeed_sampling.h"
#include "tasks/scheduler.h"

// 200 Hz 采集滤波，50 Hz 返回一个新结果（含失效结果）。
bool FlightTasks::airSensor(AirSensorState &sensor, uint32_t elapsedUs, AirspeedSample &out,
                            ImuPipelineStats &stats) {
  const bool publish = sensor.schedule.poll(elapsedUs) == AirspeedSchedule::Action::Publish;
  return sensor.sample(publish, out, stats.airspeedReads);
}
#endif
