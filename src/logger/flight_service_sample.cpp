#include "math/units.h"
#include "logger/flight_service_sample.h"
#include "tasks/shared_state.h"
#include "system/flight_clock.h"
#include "control/control_output.h"
#include "flight_mode_manager/control_modes.h"
#include "mixer/mix_controls.h"
#include "mixer/command_generation.h"
#include "mixer/actuators/actuator_output.h"
#include "radio/radio_comm.h"
#include "parameters/control_parameters.h"
#include "system/flight_lock.h"

#if COFLY_BUILD_HIL
#include "hil/hil_clock.h"
#include "hil/hil_output.h"
#endif

using ControlParameters::configurationControlScale;
namespace {
FlightServiceSample latestSample{};
} // namespace

void copyFlightServiceSample(FlightServiceSample &destination) {
  SharedStateGuard guard;
  destination = latestSample;
}

namespace {
// 实飞由 Logger 在临界区内读取。HIL 在已提交的仿真步上同步读取。
void captureFlightServices(FlightServiceSample &s, const ControlSample *mixed) {
  const ImuFeedback *mixedImu = mixed ? &mixed->imu : nullptr;
  s.current_time = mixedImu ? current_time : micros();
  s.sampledMs = millis();
  s.dt = mixedImu ? dt : 0.0f;
  memcpy(s.quat, mixedImu ? mixedImu->quat : quat, sizeof(s.quat));
  memcpy(s.att, mixedImu ? mixedImu->att : att, sizeof(s.att));
  memcpy(s.ang_vel, mixedImu ? mixedImu->ang_vel : ang_vel, sizeof(s.ang_vel));
  memcpy(s.ang_vel_filtered, mixedImu ? mixedImu->ang_vel_filtered : ang_vel_filtered, sizeof(s.ang_vel_filtered));
  memcpy(s.ang_acc, mixedImu ? mixedImu->ang_acc : ang_acc, sizeof(s.ang_acc));
  memcpy(s.acc, mixedImu ? mixedImu->acc : acc, sizeof(s.acc));
  memcpy(s.ActuatorOutput, ActuatorOutput, sizeof(s.ActuatorOutput));
  memcpy(s.manual_input, manual_input, sizeof(s.manual_input));
  s.airspeed = airspeed;
  s.relativeAngle_raw = relativeAngle_raw;
  s.relativeAngle_ready = relativeAngle_ready;
  s.currentFlightMode = currentFlightMode;
  s.previousFlightMode = previousFlightMode;
  s.activePitchController = activePitchController;
  s.previousPitchController = previousPitchController;
  s.mixerStrategyCommand = mixerStrategyCommand;
  s.configurationControlScale = configurationControlScale;
  s.configurationAngle = Units::toRadians(ControlParameters::configurationAngle);
  s.brakeEnabled = brakeEnabled;
  s.controlModeChanged = controlModeChanged;
  s.targets = targets;
  s.equivalentRollControlOutput = equivalentRollControlOutput;
  s.segmentedRollControlOutput = segmentedRollControlOutput;
  s.rollIbsControlOutput = rollIbsControlOutput;
  s.pitchPidControlOutput = pitchPidControlOutput;
  s.pitchIndiControlOutput = pitchIndiControlOutput;
  s.rollDampingControlOutput = rollDampingControlOutput;
  s.yawRateControlOutput = yawRateControlOutput;
  s.throttleControlOutput = throttleControlOutput;
  s.configurationControlOutput = configurationControlOutput;
  s.local = commands.local;
  s.rotateValid = rotateSensorValid();
  s.locked = isFlightLocked();
  s.radioValid = radioInputValid();
  s.leftFresh = isSensorDataFresh(true);
  s.rightFresh = isSensorDataFresh(false);
  s.airspeedStatus = airspeedDiagnostics();
  s.linkTimes = lastLinkLogTimes();
#if USE_GPS_M8N && !COFLY_BUILD_HIL
  s.gps = Gps::read();
#endif
  const int raw[] = {radio_channel1_raw, radio_channel2_raw, radio_channel3_raw, radio_channel4_raw,
                     radio_channel5_raw, radio_channel6_raw, radio_channel7_raw, radio_channel8_raw};
  const float normalized[] = {radio_channel1_normalized, radio_channel2_normalized, radio_channel3_normalized, radio_channel4_normalized,
                              radio_channel5_normalized, radio_channel6_normalized, radio_channel7_normalized, radio_channel8_normalized};
  memcpy(s.radioRaw, raw, sizeof(raw));
  memcpy(s.radioNormalized, normalized, sizeof(normalized));
  const float *const attitudes[] = {att_B, att_C, att_D, att_E, att_F, att_G};
  const float rates[] = {ang_vel_B[0], ang_vel_C[0], ang_vel_D[0], ang_vel_E[0], ang_vel_F[0], ang_vel_G[0]};
  for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
    const float *angles = mixed ? mixed->peers.attitude[i] : attitudes[i];
    memcpy(s.wingAttitude[i], angles, sizeof(s.wingAttitude[i]));
    s.wingRollRate[i] = mixed ? mixed->peers.rollRate[i] : rates[i];
  }
}
} // namespace

#if !COFLY_BUILD_HIL
const FlightServiceSample &sampleFlightServices(const ControlSample &mixed) {
  static uint32_t lastRevision = 0;
  latchAuxiliarySensors();
  {
    SharedStateGuard guard;
    latchInteraircraftInputs();
    // 无新输出时保持命令，刷新当前测量。新输出只配对它实际使用的测量。
    captureFlightServices(latestSample, mixed.revision != lastRevision ? &mixed : nullptr);
    lastRevision = mixed.revision;
  }
  return latestSample;
}
#else
const FlightServiceSample &captureHilLogSample(bool header) {
  if (!header) {
    latchInteraircraftInputs();
    captureFlightServices(latestSample, &hilMixedInput());
    latestSample.sampledMs = uint32_t(Hil::simulationUs()/1000u);
  }
  return latestSample;
}
#endif
