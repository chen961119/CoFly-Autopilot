#pragma once
#include <stdint.h>

namespace Imu { struct RawBatch; }
struct AircraftPeerState;
struct AirSensorState;
struct AirspeedSample;
struct ControlSample;
struct ImuPipelineStats;

namespace FlightTasks {
// Startup 的两个初始化阶段，实现在 startup.cpp。
void initializeHardware();
void initializeFlight(ControlSample &mixed);

// 每个 *_task.cpp 的第一个函数定义是对应线程的一轮工作。等待和唤醒见 freertos.cpp。
// 由新数据、请求或收发事件触发，部分线程也会在到期时运行。
bool control(uint32_t work);
bool airspeed(const AirspeedSample &sample);
void mixer(ControlSample &mixedInput, uint32_t &lastRevision, bool mix, bool lockRequested);
void links(AircraftPeerState &peers);
void radio();
void flightModeManager();
void parameters();
uint32_t telemetry(uint32_t &debugDue);
void storage();

// 按周期运行。
void imu(Imu::RawBatch &batch, ImuPipelineStats &stats);
bool airSensor(AirSensorState &sensor, uint32_t elapsedUs, AirspeedSample &out, ImuPipelineStats &stats);
void rotate();
void hmi(const ControlSample &mixedInput);
void logger(const ControlSample &mixed);
} // namespace FlightTasks
