#pragma once

#include "interaircraft_comm/interaircraft_comm.h"
#include "sensors/sensor_processing.h"

// Logger 的 50 Hz 快照。无新混控时保留命令，更新测量并置 dt = 0。
struct FlightServiceSample {
  unsigned long current_time, sampledMs;
  float dt, quat[4], att[3], ang_vel[3], ang_vel_filtered[3], ang_acc[3], acc[3];
  float airspeed, relativeAngle_raw, relativeAngle_ready;
  int32_t strain_value[5];
  bool rotateValid, locked, radioValid, leftFresh, rightFresh;
  AirspeedDiagnostics airspeedStatus;
  int radioRaw[8];
  float radioNormalized[8], ActuatorOutput[5], manual_input[4];
  float wingAttitude[CONTROL_AIRCRAFT_SLOTS][2], wingRollRate[CONTROL_AIRCRAFT_SLOTS];
  FlightMode currentFlightMode, previousFlightMode;
  PitchController activePitchController, previousPitchController;
  float mixerStrategyCommand, configurationControlScale, configurationAngle;
  bool brakeEnabled, controlModeChanged;
  ControlTargets targets;
  EquivalentRollControlOutput equivalentRollControlOutput;
  SegmentedRollControlOutput segmentedRollControlOutput;
  PitchPidControlOutput pitchPidControlOutput;
  IndiPitchControlOutput pitchIndiControlOutput;
  RollDampingControlOutput rollDampingControlOutput;
  YawRateControlOutput yawRateControlOutput;
  ThrottleControlOutput throttleControlOutput;
  ConfigurationControlOutput configurationControlOutput;
  ActuatorCommand local;
  LinkLogTimes linkTimes;
};

void copyFlightServiceSample(FlightServiceSample &destination);
