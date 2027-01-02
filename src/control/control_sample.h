#pragma once
#include <stdint.h>
#include "control/control_types.h"

// One complete publication. All axes refer to the same integrated FIFO batch.
struct ImuFeedback {
  float att[3]{}, ang_vel[3]{}, ang_vel_filtered[3]{}, ang_acc[3]{};
  float quat[4]{}, acc[3]{};
  float dt = 0.002f; // elapsed between the controller's two observations
  float localAirspeed = -1; // 同拍本机实测空速 m/s，负值表示不可用。
};

struct ControlIntent {
  FlightMode mode = MANUAL_MODE;
  PitchController pitch = PitchController::PID;
  ControlTargets targets{};
  SlaveCommand parent{};
  float manual[4]{};
  float strategy = 1;
  RollController roll = RollController::EquivalentPid;
  bool brake = false;
};

struct ControlSample {
  ImuFeedback imu;
  AircraftPeerState peers;
  ControlIntent intent;
  // 记录两批 IMU 之间的切换，即使控制方法在下一拍前又切了回来。
  uint32_t sequence = 0, modeEpoch = 0, pitchEpoch = 0, rollEpoch = 0, throttleEpoch = 0;
  uint32_t readCycles = 0, sampleUs = 0;
  uint32_t linkUs = 0;
  float rollAirspeed = 0; // m/s，0 表示无新鲜空速。
  // One revision per complete manual or stabilized result.
  uint32_t revision = 0;
  bool automaticThrottle = false;
};

struct PitchResult {
  PitchPidControlOutput pid;
  IndiPitchControlOutput indi;
};

struct EquivalentRollResult {
  EquivalentRollControlOutput roll;
  ConfigurationControlOutput configuration;
};

struct RollResult {
  EquivalentRollResult equivalent;
  SegmentedRollControlOutput segmented;
  RollIbsControlOutput ibs;
};

namespace LinkSide {
constexpr uint8_t Left = 1, Right = 2, Both = Left | Right;
}
