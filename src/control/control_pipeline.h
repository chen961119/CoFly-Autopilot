#pragma once
#include "control/control_sample.h"

struct AircraftPeerState;
struct AirspeedSample;
extern ControlCycleOutput commands;

namespace ControlWork {
constexpr uint32_t Stabilize = 1u, Manual = 2u, Airspeed = 4u;
}
// 唯一的全量初始化入口，仅在启动或新仿真会话、所有控制任务静止时调用。
void resetControlPipeline();

// Radio and parameter changes only update the intent. Both modes run on an IMU snapshot.
void updateFlightModeManager(bool newValidFrame = true);
uint32_t publishImuWork(uint32_t readCycles, uint32_t sampleUs);
void publishPeerSamples(uint8_t sides, const AircraftPeerState &peers);

// A true result from either control path releases Mixer exactly once.
bool processStabilize(bool *rollUpdated = nullptr);
bool processManual();
bool processAirspeed(const AirspeedSample &sample);
// 实飞 Mixer 传入上次已输出的版本。仿真和回放可重复读取同一份结果。
bool mixLatestControls(ControlSample &input, const uint32_t *lastRevision = nullptr);
