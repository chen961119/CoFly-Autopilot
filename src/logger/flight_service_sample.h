#pragma once

#include "links/interaircraft_comm.h"
#include "sensors/sensor_processing.h"
#include "gps/gps.h"

// Logger 的 50 Hz 快照。无新混控时保留命令，更新测量并置 dt = 0。
struct FlightServiceSample {
  unsigned long current_time, sampledMs;
  float dt, quat[4], att[3], ang_vel[3], ang_vel_filtered[3], ang_acc[3], acc[3];
  float airspeed, relativeAngle_raw, relativeAngle_ready;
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
  RollIbsControlOutput rollIbsControlOutput;
  PitchPidControlOutput pitchPidControlOutput;
  IndiPitchControlOutput pitchIndiControlOutput;
  RollDampingControlOutput rollDampingControlOutput;
  YawRateControlOutput yawRateControlOutput;
  ThrottleControlOutput throttleControlOutput;
  ConfigurationControlOutput configurationControlOutput;
  ActuatorCommand local;
  LinkLogTimes linkTimes;
#if USE_GPS_M8N && !COFLY_BUILD_HIL
  Gps::Sample gps;
#endif
};

void copyFlightServiceSample(FlightServiceSample &destination);

#if !COFLY_BUILD_HIL
struct ControlSample;
// Logger 是唯一写者。返回值在下一次采样前有效，其他线程通过 copyFlightServiceSample 读取。
const FlightServiceSample &sampleFlightServices(const ControlSample &mixed);
#else
const FlightServiceSample &captureHilLogSample(bool header);
#endif
