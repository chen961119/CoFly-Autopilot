#pragma once
#include "air_sensor/airspeed_filter.h"

// 由 AirspeedSensor 线程持有，跨采样周期保留。
struct AirSensorState {
  AirspeedSchedule schedule;
  AirspeedFilter filter;

  // 主机在发布时刻返回一份滤波结果（包含失效状态）。
  bool sample(bool publish, AirspeedSample &out, uint32_t &readCount);
};
