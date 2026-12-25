#pragma once
#include <stdint.h>
#include "control/control_types.h"

// One complete publication. All axes refer to the same integrated FIFO batch.
struct ImuFeedback {
  float att[3]{}, ang_vel[3]{}, ang_vel_filtered[3]{}, ang_acc[3]{};
  float quat[4]{}, acc[3]{};
  float dt = 0.002f; // elapsed between the controller's two observations
  float rollIntegralDt = 0.002f; // exclude periods without a complete set of peer measurements
};

struct ControlIntent {
  FlightMode mode = MANUAL_MODE;
  PitchController pitch = PitchController::PID;
  ControlTargets targets{};
  SlaveCommand parent{};
  float manual[4]{};
  float strategy = 1;
  bool segmented = false;
  bool brake = false;
};

struct ControlSample {
  ImuFeedback imu;
  ControlIntent intent;
  uint32_t sequence = 0, modeEpoch = 0, throttleEpoch = 0, readCycles = 0, sampleUs = 0;
  // sequence counts IMU batches. revision also advances on each completed
  // controller output and is used only to suppress duplicate link traffic.
  uint32_t revision = 0;
  bool automaticThrottle = false;
};

struct PitchResult {
  PitchPidControlOutput pid;
  IndiPitchControlOutput indi;
};

struct EquivalentRollResult {
  EquivalentRollControlOutput roll;
  SegmentedRollControlOutput segmented;
  ConfigurationControlOutput configuration;
};

// Only the transition to all three inputs pending wakes EquivalentRoll. Repeated
// publications from one side replace its value without paying for another run.
class EquivalentRollGate {
public:
  enum : uint8_t { Left = 1, Right = 2, Local = 4, All = Left | Right | Local };
  bool publish(uint8_t sources) {
    const bool wasReady = pending == All;
    pending |= sources;
    return !wasReady && pending == All;
  }
  bool take() {
    if (pending != All) return false;
    pending = 0;
    return true;
  }
private:
  uint8_t pending = 0;
};
