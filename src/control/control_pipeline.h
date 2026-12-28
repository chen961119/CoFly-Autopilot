#pragma once
#include "control/control_sample.h"

struct AircraftPeerState;
namespace ControlSnapshots {
struct Inputs;
struct Outputs;
}

namespace ControlWork {
constexpr uint32_t Stabilize = 1u, Manual = 2u, Airspeed = 4u;
}
// 只计算本轮结果，调用方负责获取输入和发布输出。
void computeControl(uint32_t work, ControlSnapshots::Inputs &in, ControlSnapshots::Outputs &out);

// 唯一的全量初始化入口，仅在启动或新仿真会话、所有控制任务静止时调用。
void resetControlPipeline();

// Radio and parameter changes only update the intent. Both modes run on an IMU snapshot.
void updateFlightModeManager(bool newValidFrame = true);
uint32_t publishImuWork(uint32_t readCycles, uint32_t sampleUs);
void publishPeerSamples(uint8_t sides, const AircraftPeerState &peers, uint8_t ready = LinkSide::Both);
