#pragma once
#include "control/control_sample.h"

struct AircraftPeerState;
struct AirspeedSample;
extern ControlCycleOutput commands;

// The publication selects exactly the same jobs on the board and in SIL.
namespace ControlWork {
constexpr uint32_t Pitch = 1u, Yaw = 2u, LocalRoll = 4u, EquivalentRoll = 8u, Airspeed = 16u;
}
uint32_t publishImuWork(uint32_t readCycles, uint32_t sampleUs);
// Session reset only. No producer or consumer may be running.
void resetControlPipeline();

// IMU and Links report whether this publication completes a local/left/right set.
bool publishControlSample(uint32_t readCycles, uint32_t sampleUs);
bool publishPeerSamples(uint8_t sides, const AircraftPeerState &peers);
bool processPitch();
bool processYaw();
bool processLocalRoll();
bool processEquivalentRoll();
bool processAirspeed(const AirspeedSample &sample);

// Repeatable read of the latest completed result on each channel. Only an
// empty pipeline (no IMU publication yet) prevents mixing.
bool mixLatestControls(ControlSample &input);
