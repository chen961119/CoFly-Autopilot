#include <Arduino.h>
#include "system/frame_rx.h"
#include <FreeRTOS.h>
#include <cstdio>
#include <cmath>
#include <algorithm>
#include <cstring>
#include "../../teensy_hitl/plants/flexible/ElevatorServo.h"
#include "../../teensy_hitl/plants/flexible/ThrottleActuator.h"
#include "config/aircraft_config.h"
#include "config/serial_config.h"
#include "math/units.h"
#include "tasks/flight_tasks.h"
#include "flight_mode_manager/control_modes.h"
#include "control/controller_instances.h"
#include "control/control_pipeline.h"
#include "control/control_snapshots.h"
#include "mixer/mix_controls.h"
#include "mixer/common_master_mixer.h"
#include "mixer/command_generation.h"
#include "control/control_output.h"
#include "links/interaircraft_comm.h"
#include "parameters/control_parameters.h"
#include "radio/radio_comm.h"
#include "sensors/sensor_processing.h"

// Keep the individual mode assertions short. Both paths call the firmware entry point.
static bool processStabilize() { return FlightTasks::control(ControlWork::Stabilize); }
static bool processManual() { return FlightTasks::control(ControlWork::Manual); }

float ang_vel[3], ang_vel_filtered[3], ang_acc[3], acc[3], dt = 0.002f;
float imuGyro[3], imuAccel[3];
float freshLocalAirspeed() { return -1.0f; } // No local pitot publisher in this harness.
void initializeAngularAccelerationFilters(float) {}
int32_t pwm_servo1_min_us = 1000, pwm_servo1_max_us = 2000;
int32_t pwm_servo2_min_us = 1000, pwm_servo2_max_us = 2000;
int32_t pwm_channel1_rev = -1, pwm_channel2_rev = 1;
float pwm_channel1_trim = 1500, pwm_channel2_trim = 1500;
int32_t pwm_servo3_min_us = 1000, pwm_servo3_max_us = 2000;
int32_t pwm_channel3_rev = 1, pwm_channel3_mode = 0;
float pwm_channel3_trim = 1500;
float invSqrt(float x) { return 1 / std::sqrt(x); }
float keeppositive(float x) { return x > 0 ? x : 0; }
bool deviceRebootPending() { return false; }
bool parameterRebootRequired() { return false; }
bool queueUsbDiagnosticOutput(const char *, size_t) { return true; }

#include "system/uart_rx.h"
static unsigned wakes[unsigned(FrameRx::Source::Can) + 1]{};
void FrameRx::notifyAfterControl(FrameRx::Source source) { notifyFromISR(source); }
void FrameRx::notifyFromISR(FrameRx::Source source) { ++wakes[unsigned(source)]; }
static void append(Stream &port, const std::vector<uint8_t> &frame, bool idle = true) {
  assert(&port == &SbusSerial);
  UartRx::inject(FrameRx::Source::Radio, frame.data(), frame.size(), idle);
}

namespace CanFdDriver {
extern Frame incoming[rxCount], outgoing[txCount];
}

static uint32_t publishStep(uint32_t cycles, uint32_t sampleUs) {
  updateFlightModeManager();
  return publishImuWork(cycles, sampleUs);
}

static void checkRollStartup() {
  ControlParameters::flight_mode = 1;
  // A nonzero local rate makes the first equivalent roll result observable.
  const float savedRate = ang_vel_filtered[0];
  ang_vel_filtered[0] = .25f;
  const float expectedRate = .25f / aircraftCount();
  // All six startup orders. The closing wing frame cannot wake a controller.
  constexpr uint8_t local = 4;
  const uint8_t sources[]{local, LinkSide::Left, LinkSide::Right};
  for (const auto a : sources) for (const auto b : sources) {
    if (a == b) continue;
    resetControlPipeline();
    AircraftPeerState peers{};
    ControlSample frame;
    for (auto source : {a, b, b, uint8_t(7 ^ a ^ b)}) {
      nowUs += 2000;
      if (source == local) {
        assert(publishStep(1, nowUs) == ControlWork::Stabilize);
        assert(processStabilize());
      } else {
        publishPeerSamples(source, peers);
        assert(!processStabilize());
      }
    }
    assert(mixLatestControls(frame));
    const bool bothBeforeImu = a != local && b != local;
    assert(std::fabs(equivalentRollControlOutput.equivalentRollRate -
                     (bothBeforeImu ? expectedRate : 0.f)) < 1e-6f);
    nowUs += 2000;
    assert(publishStep(2, nowUs) == ControlWork::Stabilize);
    assert(processStabilize() && !processStabilize());
    assert(mixLatestControls(frame));
    assert(std::fabs(equivalentRollControlOutput.equivalentRollRate - expectedRate) < 1e-6f);
  }
  ang_vel_filtered[0] = savedRate;
  resetControlPipeline();
}

static void finishLocal(ControlSample &frame) {
  assert(processStabilize());
  assert(!processStabilize() && !processManual());
  assert(mixLatestControls(frame));
}

static AirspeedSample filterAndPublish(AirspeedFilter &filter, AirspeedReading raw, uint32_t now, float hz) {
  filter.update(raw, now, hz);
  return filter.publish();
}

static void master() {
  AirspeedFilter sensor;
  AirspeedSchedule airSchedule;
  ControlSample frame;
  AircraftPeerState peers;
  assert(!mixLatestControls(frame));
  // Isolate the AC rate integrator to check the first step after an outage.
  ControlParameters::Kff_FLAP_RATE = ControlParameters::Kp_FLAP_RATE = 0.f;
  ControlParameters::Ki_FLAP_RATE = 1.f;
  ControlParameters::configurationControlScale = 1.f;
  ControlParameters::flight_mode = 1;
  nowUs = 0xffff0000u;
  for (unsigned n = 1; n <= 500; ++n) {
    nowUs += n % 2 ? 1990 : 2010;
    ang_vel_filtered[0] = 0.25f;
    if (!aircraftIsSingle()) {
      peers.rollRate[0] = 1;
      publishPeerSamples(LinkSide::Left, peers);
      peers.rollRate[0] = 2;
      publishPeerSamples(LinkSide::Left, peers);
      peers.rollRate[1] = 1;
      publishPeerSamples(LinkSide::Right, peers);
      assert(!processStabilize());
    }
    assert(publishStep(n, nowUs) == ControlWork::Stabilize);
    ang_vel_filtered[0] = 42; // A later sensor write must not change the snapshot.
    if (!aircraftIsSingle() && n == 1) {
      auto newer = peers;
      newer.attitude[0][0] = .09f;
      newer.rollRate[0] = 3.f;
      publishPeerSamples(LinkSide::Left, newer);
    }
    // The latest raw IMU cannot be mixed with the previous controller results.
    if (n == 1) assert(!mixLatestControls(frame));
    else assert(mixLatestControls(frame) && frame.sequence == n - 1);
    finishLocal(frame);
    const auto action = airSchedule.poll((n - 1) * 2000u);
    if (action != AirspeedSchedule::Action::Wait) {
      sensor.update({nowUs, 15.f, true}, nowUs, 2.f);
      if (action == AirspeedSchedule::Action::Publish) assert(FlightTasks::airspeed(sensor.publish()));
    }
    assert(mixLatestControls(frame) && frame.sequence == n);
    assert(frame.imu.ang_vel_filtered[0] == .25f);
    // Re-reading the completed result for diagnostics must not
    // integrate a second time or trigger a duplicate link publication.
    const auto revision = frame.revision;
    const auto heldPitch = pitchPidControlOutput.pidOutput;
    assert(mixLatestControls(frame) && frame.sequence == n && frame.revision == revision);
    assert(pitchPidControlOutput.pidOutput == heldPitch);
    assert(std::fabs(rollDampingControlOutput.dampingCommand + ControlParameters::k_Clp * .25f) < 1e-6f);
    if (!aircraftIsSingle()) {
      assert(std::fabs(equivalentRollControlOutput.equivalentRollRate - 3.25f / aircraftCount()) < 1e-6f);
      assert(frame.peers.attitude[0][0] == 0.f && frame.peers.rollRate[0] == 2.f);
      assert(configurationControlOutput.measuredRates[0] ==
             frame.peers.rollRate[0] - frame.imu.ang_vel_filtered[0]);
      assert(publishChildCommands(revision));
      assert(!publishChildCommands(frame.revision));
      pollFlightLinks(peers);
      pollFlightLinks(peers);
      assert(linkFrameCounts().leftTx == n * (aircraftCount()/2) && linkFrameCounts().rightTx == n * (aircraftCount()/2));
    }
  }
  if (aircraftIsSingle()) {
    assert(!linkFrameCounts().leftTx && !linkFrameCounts().rightTx);
    assert(!processStabilize());
    return;
  }
  ang_vel_filtered[0] = .25f;
  const auto beforeGap = configurationControlOutput.pidOutputs[1];
  for (unsigned n = 0; n < 50; ++n) {
    nowUs += 2000;
    peers.rollRate[1] = -1;
    peers.rollRate[0] = 42; // Publishing right cannot overwrite left.
    publishPeerSamples(LinkSide::Right, peers);
    assert(!processStabilize());
    assert(publishStep(n, nowUs) == ControlWork::Stabilize);
    finishLocal(frame);
    assert(configurationControlOutput.measuredRates[0] == 1.75f);
    assert(configurationControlOutput.measuredRates[1] == -1.25f);
  }
  assert(std::fabs(configurationControlOutput.pidOutputs[1] - beforeGap - 1.25f * .100f) < 5e-6f);
  // Both wings arrive 5 us apart after IMU published. Neither can run another PID.
  nowUs += 2000;
  assert(publishStep(600, nowUs) == ControlWork::Stabilize);
  peers.rollRate[0] = .3f;
  publishPeerSamples(LinkSide::Left, peers);
  finishLocal(frame);
  assert(configurationControlOutput.measuredRates[0] == 1.75f);
  const auto held = frame;
  nowUs += 5;
  peers.rollRate[1] = -.97f;
  publishPeerSamples(LinkSide::Right, peers);
  assert(!processStabilize() && mixLatestControls(frame) && frame.revision == held.revision);
  nowUs += 1995;
  assert(publishStep(601, nowUs) == ControlWork::Stabilize);
  finishLocal(frame);
  assert(std::fabs(frame.imu.dt - .002f) < 1.e-7f);
  assert(std::fabs(configurationControlOutput.measuredRates[0] - .05f) < 1.e-6f);
  assert(std::fabs(configurationControlOutput.measuredRates[1] + 1.22f) < 1.e-6f);
  assert(publishChildCommands(frame.revision));
  assert(!publishChildCommands(frame.revision));
  pollFlightLinks(peers);
  // A due SYNC defers commands until the simulated TX-complete interrupt.
  if (flightLinkWritePending()) pollFlightLinks(peers);
  assert(!flightLinkWritePending());
  // Both wings silent. Keep the last measurements and integrate actual IMU time.
  for (const uint32_t gapUs : {4000u, 12000u, 120000u}) {
    const float before = configurationControlOutput.pidOutputs[1];
    nowUs += gapUs;
    assert(publishStep(602, nowUs) == ControlWork::Stabilize);
    finishLocal(frame);
    assert(std::fabs(configurationControlOutput.pidOutputs[1] - before - 1.22f * gapUs * 1.e-6f) < 1e-6f);
  }
  nowUs += 2000;
  assert(publishStep(603, nowUs) == ControlWork::Stabilize);
  nowUs += 2000;
  assert(publishStep(604, nowUs) == ControlWork::Stabilize);
  finishLocal(frame);
  assert(frame.readCycles == 604 && std::fabs(frame.imu.dt - .004f) < 1.e-7f);

  // A mode switch cancels pending stabilized work. Manual also waits for the next IMU.
  assert(publishImuWork(605, nowUs+2000) == ControlWork::Stabilize);
  ControlParameters::flight_mode = 0;
  updateFlightModeManager();
  assert(!processStabilize() && !processManual() && !mixLatestControls(frame));
  nowUs += 4000;
  assert(publishImuWork(606, nowUs) == ControlWork::Manual);
  assert(processManual() && mixLatestControls(frame) && currentFlightMode == MANUAL_MODE);
  assert(equivalentRollControlOutput.pidOutput == 0 && configurationControlOutput.pidOutputs[0] == 0);
  assert(linkFrameCounts().leftTx == 501 * (aircraftCount()/2));
  assert(linkFrameCounts().rightTx == 501 * (aircraftCount()/2));

  // Mixer can reuse the airspeed output, but manual/idle must override it.
  ControlParameters::airspeed_control_enabled = 1;
  ControlParameters::flight_mode = 1;
  nowUs += 2000;
  assert(publishStep(604, nowUs) == ControlWork::Stabilize);
  assert(FlightTasks::airspeed(filterAndPublish(sensor, {nowUs, 15.f, true}, nowUs, 2.f)));
  // The first fresh sample after a long outage restores feedback immediately.
  finishLocal(frame);
  assert(mixLatestControls(frame) && throttleControlOutput.speedControlActive);
  assert(std::fabs(throttleControlOutput.filteredAirspeed - 15.f) < 1.e-5f && throttleControlOutput.integralTerm == 0.f);
  nowUs += 20000;
  assert(publishStep(605, nowUs) == ControlWork::Stabilize);
  assert(FlightTasks::airspeed(filterAndPublish(sensor, {nowUs, 14.f, true}, nowUs, 2.f)));
  finishLocal(frame);
  assert(mixLatestControls(frame) && throttleControlOutput.speedControlActive);
  const auto heldThrottle = throttleControlOutput;
  assert(mixLatestControls(frame));
  nowUs += 2000;
  assert(publishStep(605, nowUs) == ControlWork::Stabilize);
  finishLocal(frame);
  assert(mixLatestControls(frame));
  assert(throttleControlOutput.integralTerm == heldThrottle.integralTerm);
  radio_channel3_normalized = -1;
  nowUs += 2000;
  assert(publishStep(606, nowUs) == ControlWork::Stabilize);
  finishLocal(frame);
  assert(mixLatestControls(frame) && !throttleControlOutput.speedControlActive);
  assert(throttleControlOutput.throttleCommand == 0.f);

  // Both roll algorithms consume the same IMU snapshot. A disabled
  // configuration PID must not cancel the segmented angle targets.
  ControlParameters::roll_controller = 1;
  ControlParameters::configurationAngle = 5.f;
  ControlParameters::configurationControlScale = 0;
  nowUs += 2000;
  assert(publishStep(607, nowUs) == ControlWork::Stabilize);
  publishPeerSamples(LinkSide::Both, peers);
  finishLocal(frame);
  assert(mixLatestControls(frame));
  assert(segmentedRollControlOutput.selected && segmentedRollControlOutput.valid);
  assert(std::fabs(segmentedRollControlOutput.angleTarget[0] - .08726646f) < 1.e-6f);
  assert(std::fabs(segmentedRollControlOutput.angleTarget[1] + .08726646f) < 1.e-6f);
  assert(configurationControlOutput.pidOutputs[0] == 0 && equivalentRollControlOutput.pidOutput == 0);
  ControlParameters::roll_controller = 0;
  nowUs += 2000;
  assert(publishStep(608, nowUs) == ControlWork::Stabilize);
  publishPeerSamples(LinkSide::Both, peers);
  finishLocal(frame);
  assert(mixLatestControls(frame));
  assert(!segmentedRollControlOutput.selected);
}

static void slave(bool left) {
  SlaveCommand cmd;
  cmd.mode = STABILIZE_MODE;
  cmd.pitchController = PitchController::INDI;
  cmd.target.pitch = .1234567f;
  auto send = [&] {
    assert(AircraftCommandLink::setCommandLink(aircraftId()-2, cmd, CanFdDriver::incoming[0]));
  };
  AircraftPeerState peers;
  att[0] = .2f;
  ang_vel_filtered[0] = -.45f;
  for (int n = 0; n < 500; ++n) {
    nowUs += n % 2 ? 1990 : 2010;
    assert(publishLocalImuState());
    pollFlightLinks(peers);
    pollFlightLinks(peers);
  }
  assert(AircraftSensorLink::getSensorLink(left ? 0 : 1, CanFdDriver::outgoing[0], peers));
  assert(peers.rollRate[left ? 0 : 1] == -.45f);
  send();
  pollFlightLinks(peers);
  assert(latestParentCommand().target.pitch == cmd.target.pitch);
  assert(linkFrameCounts().stateTx == 500);
  assert(ControlParameters::pitch_controller == 0); // 参数任务尚未运行，本拍已按主机选择控制。
  assert(publishStep(1, nowUs) == ControlWork::Stabilize);
  ControlSample frame;
  finishLocal(frame);
  assert(pitchIndiControlOutput.isValid);
  const auto sameImu = frame.sequence;
  assert(rollDampingControlOutput.dampingCommand != 0);
  cmd.suppressRollDamping = true;
  cmd.masterContribution.throttle = .375f;
  send();
  pollFlightLinks(peers);
  assert(mixLatestControls(frame) && frame.sequence == sameImu);
  assert(rollDampingControlOutput.dampingCommand != 0); // still the previous IMU snapshot
  assert(commands.local.throttle == 0 && !processStabilize() && !processManual());
  nowUs += 2000;
  assert(publishImuWork(2, nowUs) == ControlWork::Stabilize);
  finishLocal(frame);
  assert(std::fabs(commands.local.throttle - .375f) < .001f);
  assert(frame.intent.parent.suppressRollDamping == (aircraftCount()==3));
  assert((rollDampingControlOutput.dampingCommand == 0) == (aircraftCount()==3));
  cmd.mode = MANUAL_MODE;
  cmd.masterContribution.elevator = -.25f;
  send();
  pollFlightLinks(peers);
  assert(!processManual() && !processStabilize());
  nowUs += 2000;
  assert(publishImuWork(3, nowUs) == ControlWork::Manual);
  assert(processManual() && mixLatestControls(frame) && currentFlightMode == MANUAL_MODE);
  assert(!frame.intent.parent.suppressRollDamping && rollDampingControlOutput.dampingCommand != 0);
  assert(std::fabs(commands.local.elevator + .25f) < .001f);
}

// A target change must reach both rate loops in this same IMU batch.
static void checkCascadeTiming() {
  using namespace ControlParameters;
  resetControlPipeline();
  flight_mode = 1;
  pitch_controller = roll_controller = 0;
  Kp_roll_angle = Kp_pitch_angle = 1;
  Kp_roll_rate = Kp_pitch_rate = 1;
  Ki_roll_angle = Ki_roll_rate = Ki_pitch_angle = Ki_pitch_rate = 0;
  Kff_roll_rate = Kff_pitch_rate = Kd_roll_rate = Kd_pitch_rate = 0;
  B_loop_roll = B_loop_pitch = 1;
  radio_channel1_normalized = radio_channel2_normalized = .3f;
  att[0] = att[1] = 0;
  ang_vel_filtered[0] = ang_vel_filtered[1] = ang_vel_filtered[2] = 0;
  AircraftPeerState peers{};
  publishPeerSamples(LinkSide::Both, peers);
  ControlSample frame;
  for (float sign : {1.f, -1.f}) {
    radio_channel1_normalized = radio_channel2_normalized = .3f * sign;
    nowUs += 2000;
    assert(publishStep(1, nowUs) == ControlWork::Stabilize);
    finishLocal(frame);
    assert(std::fabs(pitchPidControlOutput.pidOutput - frame.intent.targets.pitch) < 1.e-6f);
    assert(std::fabs(equivalentRollControlOutput.pidOutput - frame.intent.targets.roll) < 1.e-6f);
  }
  if (aircraftIsSingle()) return;
  // Isolate D. One wing changes by 0.03 rad/s, 5 us after the other.
  Kd_roll_rate = .012f;
  Kp_roll_rate = 0;
  nowUs += 500;
  publishPeerSamples(LinkSide::Left, peers);
  nowUs += 5;
  peers.rollRate[1] = .03f;
  publishPeerSamples(LinkSide::Right, peers);
  assert(!processStabilize());
  nowUs += 1495;
  assert(publishImuWork(2, nowUs) == ControlWork::Stabilize);
  finishLocal(frame);
  assert(std::fabs(equivalentRollControlOutput.pidOutput + .012f * .03f / aircraftCount() / .002f) < 1.e-5f);
}

// Isolate the I terms without changing
// the other loop's history when one gain is zeroed and then restored.
static void checkIndividualIntegrals() {
  using namespace ControlParameters;
  auto near = [](float value, float expected) { assert(std::fabs(value - expected) < 1.e-7f); };
  Kp_pitch_angle = Kp_pitch_rate = Kff_pitch_rate = Kd_pitch_rate = 0.f;
  Kp_roll_angle = Kp_roll_rate = Kff_roll_rate = Kd_roll_rate = 0.f;
  B_loop_roll = B_loop_pitch = 1.f;
  RollPid roll;
  PitchPidController pitch;
  ImuFeedback imu;
  imu.ang_vel_filtered[1] = -1.f;
  auto step = [&](float angleKi, float rateKi, float angleI, float rateI) {
    Ki_roll_angle = Ki_pitch_angle = angleKi;
    Ki_roll_rate = Ki_pitch_rate = rateKi;
    roll.updateAttitude(1.f, 0.f, imu.dt, false);
    const auto r = roll.updateRate(-1.f, imu.dt);
    PitchPidControlOutput p{};
    pitch.updateAttitude(1.f, imu, false);
    pitch.updateRate(imu, p);
    near(r.rateTarget, angleI);
    near(p.rateTarget, angleI);
    near(r.pidOutput, rateI);
    near(p.pidOutput, rateI);
  };
  step(1, 1, 0, 0); // cold start suppresses I even without an explicit restart
  step(1, 1, .002f, .002004f);
  step(0, 1, 0, .004004f);
  step(1, 0, .002f, 0);
  step(1, 1, .004f, .002008f);

  if (!aircraftIsSingle()) {
    EquivalentRollController controller;
    ControlSample sample;
    sample.intent.mode = STABILIZE_MODE;
    EquivalentRollResult out{};
    configurationControlScale = Kp_Flap = 1.f;
    Kff_FLAP_RATE = Kp_FLAP_RATE = 0.f;
    for (int i = 0; i < 6; ++i) sample.intent.targets.configuration[i] = .1f * (i + 1);
    Ki_FLAP_RATE = 1.f;
    controller.updateAttitude(sample, {}, {}, false, out);
    controller.updateRate(sample.imu, out);
    for (float value : out.configuration.pidOutputs) near(value, 0);
    for (float gain : {1.f, 0.f, 1.f}) {
      Ki_FLAP_RATE = gain;
      controller.updateAttitude(sample, {}, {}, false, out);
      controller.updateRate(sample.imu, out);
      for (int i = 0; i < 6; ++i)
        near(out.configuration.pidOutputs[i], gain * sample.intent.targets.configuration[i] * imu.dt);
    }

    // A 120 ms gap used to discard the segmented result and reset its PID.
    SegmentedRollController segments;
    SegmentedRollControlOutput split{};
    RollFeedback feedback;
    feedback.valid = true;
    for (float &rate : feedback.rate) rate = -1.f;
    segments.updateAttitude(sample.intent.targets.segmentedRoll, feedback, imu, true, split);
    segments.updateRate(imu, split);
    imu.dt = .120f;
    segments.updateAttitude(sample.intent.targets.segmentedRoll, feedback, imu, false, split);
    segments.updateRate(imu, split);
    assert(split.valid);
    for (int i = 0; i < aircraftCount() - 1; ++i)
      near(split.pidOutputs[i], .120f);
  }

  ThrottleController speed;
  airspeed_control_enabled = 1;
  airspeed_min = 8.f;
  airspeed_max = 22.f;
  throttle_cruise = .4f;
  Kp_airspeed = .1f;
  Ki_airspeed = .5f;
  AirspeedFilter sensor;
  uint32_t t = 0;
  auto next = [&]() {
    for (uint32_t elapsed = 0; elapsed < AirspeedPublishPeriodUs; elapsed += AirspeedSamplePeriodUs) {
      t += AirspeedSamplePeriodUs;
      sensor.update({t, 14.f, true}, t, 2.f);
    }
    return speed.update(.5f, true, 1, sensor.publish());
  };
  near(next().integralTerm, 0);
  for (float gain : {.5f, 0.f, .5f}) {
    Ki_airspeed = gain;
    const auto out = next();
    near(out.integralTerm, gain * .02f);
    near(out.throttleCommand, .5f + gain * .02f);
  }
}

static void checkIndiDelay() {
  using namespace ControlParameters;
  const auto delay = indi_pitch_servo_delay_ms, tau = indi_pitch_servo_tau_ms;
  assert(delay == 10.f && tau == 15.f && indi_pitch_effectiveness == -275.f);
  PitchIndiController controller;
  ImuFeedback imu;
  imu.ang_acc[1] = 18.f;
  IndiPitchControlOutput out;
  const uint32_t start = 0xfffff000u;
  uint32_t previous = 0;
  auto step = [&](uint32_t offset, bool restart = false) {
    imu.dt = previous == offset ? .002f : (offset - previous) * 1.e-6f;
    previous = offset;
    controller.updateAttitude(0, imu, restart);
    controller.updateRate(imu, start + offset, out);
  };
  step(0, true);
  const float initial = out.delta_e_cmd;
  for (uint32_t t = 2000; t < 10000; t += 2000) {
    step(t);
    assert(out.delta_e_hat == 0.f);
  }
  step(10000);
  assert(initial != 0.f && std::fabs(out.delta_e_hat - initial * (2.f / 17.f)) < 1.e-6f);

  indi_pitch_servo_tau_ms = 0;
  previous = 0;
  step(0, true);
  const float first = out.delta_e_cmd;
  step(2000);
  const float second = out.delta_e_cmd;
  assert(first != 0 && std::fabs(first - second) > 1.e-5f);
  step(4000);
  step(6000);
  assert(out.delta_e_hat == 0);
  step(10000);
  assert(std::fabs(out.delta_e_hat - first) < 1.e-6f);
  step(13000); // t - delay = 3 ms, hold the 2 ms command across micros() wrap.
  assert(std::fabs(out.delta_e_hat - second) < 1.e-6f);
  indi_pitch_servo_delay_ms = 0;
  step(15000);
  assert(std::fabs(out.delta_e_hat - out.delta_e_cmd) < 1.e-6f);
  indi_pitch_servo_delay_ms = 200.f;
  float commands[160];
  for (unsigned i = 0; i < 160; ++i) {
    step(17000 + i * 2000, i == 0);
    commands[i] = out.delta_e_cmd;
    assert(std::fabs(out.delta_e_hat - (i < 100 ? 0 : commands[i - 100])) < 1.e-6f);
  }
  indi_pitch_servo_delay_ms = delay;
  indi_pitch_servo_tau_ms = tau;
}

static void checkFlexibleThrottle() {
  constexpr double trim = 0.33, limit = 5.17;
  tony::ThrottleActuator idle(trim, limit), half(trim, limit), full(trim, limit), steady(trim, limit);
  for (int k = 1; k <= 200; ++k) {
    // Step at t=0. The actuator holds trim through t=10 ms.
    const double decay = std::exp(-std::max(0, 2 * k - 10) / 15.0);
    assert(std::abs(idle.step(-0.1) - trim * decay) < 1e-12);
    assert(std::abs(half.step(0.5) - (trim * decay + 0.5 * limit * (1 - decay))) < 1e-12);
    assert(std::abs(full.step(1.1) - (trim * decay + limit * (1 - decay))) < 1e-12);
    assert(std::abs(steady.step(trim / limit) - trim) < 1e-12);
  }
  for (int k = 1; k <= 5; ++k) assert(std::abs(full.step(0.0) - limit) < 1e-10);
  assert(std::abs(full.step(0.0) - limit * std::exp(-2.0 / 15.0)) < 1e-10);
}

static void checkFlexibleServoDelay() {
  static_assert(tony::ServoDelay::stepMs == 2 && tony::ServoDelay::delaySteps == 5);
  tony::ServoDelay left, right;
  tony::ElevatorServo elevator;
  for (int k = 0; k < 15; ++k) {
    const double delayed = k < 5 ? 0.0 : k - 4.0;
    assert(left.step(k + 1.0) == delayed);
    assert(right.step(-k - 1.0) == -delayed);
    const double position = elevator.step(1.0);
    if (k < 5) assert(position == 0.0);
    if (k == 5) assert(std::abs(position - 2.0 / 17.0) < 1.e-12);
  }
}

// Use the production SBUS decoder, channel filter and control snapshots while
// withholding IMU publications. Each channel occupies 11 little-endian bits.
static std::vector<uint8_t> sbusPacket(uint16_t roll, uint16_t throttle, uint8_t flags) {
  std::vector<uint8_t> frame(25);
  frame[0] = 0x0f;
  frame[23] = flags;
  for (unsigned i = 0; i < 16; ++i) {
    const uint16_t value = i == 0 ? roll : i == 2 ? throttle : 992;
    for (unsigned b = 0; b < 11; ++b) {
      const unsigned bit = i * 11 + b;
      frame[1 + bit / 8] |= ((value >> b) & 1) << (bit % 8);
    }
  }
  return frame;
}

static void radioFrame(uint16_t roll, uint16_t throttle, uint8_t flags) {
  nowUs += 10000;
  append(SbusSerial, sbusPacket(roll, throttle, flags));
  assert(pollRadioInput());
  const bool accepted = latchRadioInput();
  assert(accepted == !(flags & 8));
  assert(takeNewRadioInput() == accepted && !takeNewRadioInput());
  updateFlightModeManager(accepted);
  assert(!processManual() && !processStabilize());
}

static void checkRadioAndImuTriggers() {
  resetControlPipeline();
  radioSetup();
  ControlParameters::flight_mode = 0;
  ControlParameters::airspeed_control_enabled = 0;

  // Boot without a receiver. No synthetic command from stale normalized values,
  // including a throttle channel whose normalized zero would map to 50%.
  radio_channel1_normalized = .8f;
  radio_channel3_normalized = 0;
  assert(!pollRadioInput() && !latchRadioInput() && !radioInputValid());
  assert(radioInputStatus() == RadioInputStatus::Missing);
  updateFlightModeManager(false);
  assert(!processManual());
  radioFrame(1811, 1811, 8);
  assert(!radioInputValid() && radio_channel1_raw == 0 && radio_channel3_raw == 0);
  assert(radioInputStatus() == RadioInputStatus::Failsafe);
  assert(radio_channel1_normalized == .8f && radio_channel3_normalized == 0);
  // A complete packet that was already stale when consumed cannot seed the filter.
  append(SbusSerial, sbusPacket(1811, 1811, 0));
  nowUs += 250001;
  assert(pollRadioInput() && !latchRadioInput() && !radioInputValid());
  assert(radioInputStatus() == RadioInputStatus::Timeout);
  updateFlightModeManager(false);
  assert(!processManual());
  ControlParameters::flight_mode = 1;
  updateFlightModeManager(false);
  assert(publishImuWork(40, nowUs) == ControlWork::Stabilize);
  ControlSample startup;
  finishLocal(startup);
  for (float x : startup.intent.manual) assert(x == 0);
  const auto &initial = startup.intent.targets;
  assert(initial.roll == 0 && initial.pitch == 0 && initial.yawRate == 0 && initial.throttle == 0);
  assert(throttleControlOutput.throttleCommand == 0);
  resetControlPipeline();
  ControlParameters::flight_mode = 0;
  radioFrame(992, 992, 0);
  const int neutral = int(992 * .615f + 895.f);
  assert(radio_channel1_raw == neutral && radio_channel2_raw == neutral &&
         radio_channel3_raw == neutral && radio_channel4_raw == neutral);
  ControlSample old, next;
  assert(radioInputValid() && !mixLatestControls(old));
  assert(radioInputStatus() == RadioInputStatus::Valid);
  assert(publishImuWork(41, nowUs) == ControlWork::Manual && processManual() && !processManual());
  assert(mixLatestControls(old) && old.sequence == 1);
  nowUs += 2000;
  assert(publishImuWork(42, nowUs) == ControlWork::Manual && processManual());
  assert(mixLatestControls(old) && old.sequence == 2);
  radioFrame(992, 992, 0);
  radioFrame(1800, 1700, 4);
  assert(sbusLostFrameCount() == 1 && radioInputValid());
  assert(!mixLatestControls(next, &old.revision));
  assert(publishImuWork(43, nowUs) == ControlWork::Manual && processManual());
  assert(mixLatestControls(next, &old.revision));
  assert(next.sequence == old.sequence + 1 && next.sampleUs == nowUs);
  assert(next.revision != old.revision && manual_input[0] > .6f);
  assert(throttleControlOutput.throttleCommand > .75f);
  assert(commands.local.throttle == next.intent.manual[2]);
  assert(!processStabilize());
  if (!aircraftIsSingle()) assert(publishChildCommands(next.revision));
  const auto held = next;
  nowUs += 4000;
  assert(!pollRadioInput() && !latchRadioInput());
  updateFlightModeManager(false);
  assert(!processManual());
  // A second wake for the same result must not overwrite a previous output.
  const float throttle = commands.local.throttle;
  commands.local.throttle = -1.0f;
  assert(!mixLatestControls(next, &held.revision) && commands.local.throttle == -1.0f);
  commands.local.throttle = throttle;
  assert(mixLatestControls(next) && next.revision == held.revision);
  assert(next.intent.manual[0] == held.intent.manual[0] && sbusLostFrameCount() == 1);

  ControlParameters::flight_mode = 1;
  radioFrame(200, 200, 0);
  assert(!mixLatestControls(next) && !processStabilize());
  assert(publishImuWork(43, nowUs) == ControlWork::Stabilize);
  finishLocal(next);
  assert(next.modeEpoch != held.modeEpoch && next.intent.targets.roll < 0);
  assert(next.intent.targets.throttle < held.intent.targets.throttle);
  radioFrame(1800, 1700, 0);
  assert(mixLatestControls(next) && next.intent.targets.roll < 0 && !processStabilize());
  AirspeedFilter sensor;
  ControlParameters::airspeed_control_enabled = 1;
  updateFlightModeManager();
  assert(FlightTasks::airspeed(filterAndPublish(sensor, {nowUs, 14.f, true}, nowUs, 2.f)));
  nowUs += 20000;
  assert(FlightTasks::airspeed(filterAndPublish(sensor, {nowUs, 14.f, true}, nowUs, 2.f)));
  assert(!processStabilize() && !processManual());
  assert(publishImuWork(44, nowUs) == ControlWork::Stabilize);
  finishLocal(next);
  assert(throttleControlOutput.speedControlActive);
  const uint32_t speedEpoch = next.throttleEpoch;
  for (int i = 0; i < 5; ++i) radioFrame(992, 172, 0);
  assert(publishImuWork(45, nowUs) == ControlWork::Stabilize);
  finishLocal(next);
  assert(next.throttleEpoch != speedEpoch && !throttleControlOutput.speedControlActive);
  assert(commands.local.throttle == 0.f);
  const int lastRoll = radio_channel1_raw;
  const int lastThrottle = radio_channel3_raw;
  radioFrame(1800, 992, 0x0c);
  assert(!radioInputValid() && sbusLostFrameCount() == 2);
  assert(radio_channel1_raw == lastRoll && radio_channel3_raw == lastThrottle);
  radioFrame(992, 992, 0);
  assert(radioInputValid() && radio_channel1_raw == neutral);
  nowUs += 250001;
  assert(!radioInputValid());
  assert(publishImuWork(46, nowUs) == ControlWork::Stabilize);
  finishLocal(next);

  // Two complete frames and the beginning of a third can be waiting after
  // a late 4 ms wake. Publish the latest complete one and retain the fragment.
  const auto rxBefore = FrameRx::radioFrames();
  const auto tail = sbusPacket(200, 992, 4);
  append(SbusSerial, sbusPacket(200, 992, 12));
  append(SbusSerial, sbusPacket(1800, 992, 4));
  const auto notified = wakes[0];
  append(SbusSerial, {tail.begin(), tail.begin()+9}, false);
  assert(wakes[0] == notified);
  pollRadioInput();
  latchRadioInput();
  assert(SbusSerial.rx.empty() && radioInputValid() && sbusLostFrameCount() == 4);
  assert(radio_channel1_raw > 1700);
  nowUs += 4000;
  append(SbusSerial, {tail.begin()+9,tail.end()});
  assert(wakes[0] == notified+1);
  pollRadioInput();
  latchRadioInput();
  assert(radioInputValid() && sbusLostFrameCount() == 5 && radio_channel1_raw < 1400);
  auto broken = tail;
  broken.back() = 0xff;
  const auto before = wakes[0];
  append(SbusSerial, broken);
  assert(wakes[0] == before+1 && !pollRadioInput() && sbusLostFrameCount() == 5);
  assert(FrameRx::radioFrames() == rxBefore + 3);
  assert(radioExpiryDelayMs() == 251);
  nowUs += 251000;
  latchRadioInput();
  assert(!radioInputValid() && radioExpiryDelayMs() == UINT32_MAX);
  radioFrame(992, 992, 0);
  assert(radioInputValid() && radio_channel1_raw == neutral);

  // The same two on-wire timestamps must yield the same first recovery value,
  // even when the expiry notification was never serviced. Cross micros() wrap.
  ControlParameters::flight_mode = 0;
  const int high = int(1811 * .615f + 895.f);
  for (bool expireFirst : {false, true}) {
    nowUs = UINT32_MAX - 100000u;
    radioFrame(992, 992, 0);
    assert(publishImuWork(0, nowUs) == ControlWork::Manual && processManual());
    assert(mixLatestControls(old) && old.intent.manual[2] == .5f);
    nowUs += 250001;
    if (expireFirst) {
      assert(!pollRadioInput() && !latchRadioInput() && !radioInputValid());
      updateFlightModeManager(false);
      assert(!processManual());
      assert(!mixLatestControls(next, &old.revision) && radio_channel1_raw == neutral);
    }
    radioFrame(1811, 1811, 0);
    assert(radioInputValid() && radio_channel1_raw == high && radio_channel3_raw == high);
    assert(publishImuWork(0, nowUs) == ControlWork::Manual && processManual());
    assert(mixLatestControls(next) && next.intent.manual[0] == 1 && next.intent.manual[2] == 1);
    radioFrame(172, 172, 8);
    assert(!radioInputValid() && !mixLatestControls(old, &next.revision));
    assert(radio_channel1_raw == high && radio_channel3_raw == high);
  }
  // Exactly 250 ms is continuous. The time the task reads it is irrelevant.
  radioFrame(992, 992, 0);
  nowUs += 250000;
  append(SbusSerial, sbusPacket(1811, 1811, 0));
  nowUs += 9000;
  assert(pollRadioInput() && latchRadioInput() && radioInputValid());
  assert(radio_channel1_raw == 1857 && radio_channel3_raw == 1857);
  nowUs += 241001;
  append(SbusSerial, sbusPacket(992, 992, 0));
  assert(pollRadioInput() && latchRadioInput() && radio_channel1_raw == neutral);
}

// Changing the pitch algorithm must not invalidate other axes while the wings are silent.
static void checkPitchTransitions() {
  using namespace ControlParameters;
  resetControlPipeline();
  flight_mode = 1;
  pitch_controller = roll_controller = 0;
  configurationControlScale = 1;
  Kp_roll_rate = .17f;
  Kp_FLAP_RATE = 1;
  Kp_pitch_angle = Ki_pitch_angle = Ki_pitch_rate = Kff_pitch_rate = 0;
  Kp_pitch_rate = .315f;
  Kd_pitch_rate = .018f;
  B_loop_pitch = 1;
  att[0] = att[1] = 0;
  ang_vel_filtered[0] = .1f;
  ang_vel_filtered[2] = .12f;
  radio_channel1_normalized = radio_channel4_normalized = 0;
  ControlSample frame;
  auto step = [&](float q) {
    ang_vel_filtered[1] = q;
    nowUs += 2000;
    assert(publishImuWork(1, nowUs) == ControlWork::Stabilize);
    finishLocal(frame);
    assert(mixLatestControls(frame));
    return pitchPidControlOutput.pidOutput;
  };
  updateFlightModeManager();
  assert(std::fabs(step(.2f) + .063f) < 1.e-6f); // first sample, no D kick
  if (!aircraftIsSingle()) {
    AircraftPeerState peers{};
    peers.rollRate[0] = .3f;
    peers.rollRate[1] = .45f;
    publishPeerSamples(LinkSide::Both, peers);
    step(.2f);
  }
  const auto before = frame;
  const float roll = equivalentRollControlOutput.pidOutput;
  const float joint = configurationControlOutput.pidOutputs[0];
  const float yaw = yawRateControlOutput.pidOutput;
  const float damping = rollDampingControlOutput.dampingCommand;
  assert(roll != 0 && yaw != 0 && damping != 0 && (aircraftIsSingle() || joint != 0));
  pitch_controller = 1;
  updateFlightModeManager();
  assert(mixLatestControls(frame) && !processStabilize());
  assert(frame.revision == before.revision && frame.pitchEpoch == before.pitchEpoch);
  assert(yawRateControlOutput.pidOutput == yaw && rollDampingControlOutput.dampingCommand == damping);
  assert(equivalentRollControlOutput.pidOutput == roll && configurationControlOutput.pidOutputs[0] == joint);
  for (int i = 0; i < 50; ++i) {
    assert(step(-.2f) == 0 && pitchIndiControlOutput.isValid);
    for (int slot = 0; slot < aircraftCount() - 1; ++slot)
      assert(slaveCommands[slot].pitchController == PitchController::INDI);
    assert(frame.modeEpoch == before.modeEpoch && frame.pitchEpoch != before.pitchEpoch);
    assert(equivalentRollControlOutput.pidOutput != 0 && yawRateControlOutput.pidOutput != 0);
    if (!aircraftIsSingle()) assert(configurationControlOutput.pidOutputs[0] != 0);
  }
  pitch_controller = 0;
  updateFlightModeManager();
  assert(mixLatestControls(frame) && pitchIndiControlOutput.isValid);
  assert(std::fabs(step(-.2f) - .063f) < 1.e-6f); // back from INDI
  for (int slot = 0; slot < aircraftCount() - 1; ++slot)
    assert(slaveCommands[slot].pitchController == PitchController::PID);
  assert(std::fabs(step(-.1f) - (.0315f - .9f)) < 1.e-5f); // normal D resumes
  flight_mode = 0;
  updateFlightModeManager();
  assert(!processManual());
  assert(publishImuWork(1, nowUs) == ControlWork::Manual && processManual());
  assert(mixLatestControls(frame) && frame.modeEpoch != before.modeEpoch);
  assert(equivalentRollControlOutput.pidOutput == 0 && pitchPidControlOutput.pidOutput == 0);
  assert(publishImuWork(2, nowUs) == ControlWork::Manual && !processStabilize());
  flight_mode = 1;
  updateFlightModeManager();
  assert(std::fabs(step(.2f) + .063f) < 1.e-6f); // back from manual
}

static void checkControllerHistory() {
  using namespace ControlParameters;
  const auto near = [](float a, float b) { assert(std::fabs(a - b) < 1.e-5f); };
  B_loop_roll = B_loop_pitch = .1f;
  Kp_roll_angle = Kp_pitch_angle = 1;
  Kp_roll_rate = Kp_pitch_rate = .52f;
  Kd_roll_rate = Kd_pitch_rate = .012f;
  Ki_roll_angle = Ki_roll_rate = Ki_pitch_angle = Ki_pitch_rate = 0;
  Kff_roll_rate = Kff_pitch_rate = 0;
  ImuFeedback imu;
  RollPid roll;
  PitchPidController pitch;
  PitchPidControlOutput p;
  auto step = [&](bool change, float target, float rate) {
    imu.ang_vel_filtered[1] = rate;
    roll.updateAttitude(target, 0, imu.dt, change);
    pitch.updateAttitude(target, imu, change);
    const auto r = roll.updateRate(rate, imu.dt);
    pitch.updateRate(imu, p);
    near(p.rateTarget, r.rateTarget);
    near(p.pidOutput, r.pidOutput);
    return r;
  };
  const auto first = step(true, .3f, .2f);
  near(first.rateTarget, .3f);
  near(first.pidOutput, .052f);
  near(first.filteredPidOutput, first.pidOutput);
  near(first.filteredPidOutputDerivative, 0);
  const auto second = step(false, .2f, .2f);
  near(second.rateTarget, .29f);
  near(second.filteredPidOutputDerivative, (second.pidOutput - first.pidOutput) / imu.dt);
  const auto restart = step(true, 0, -.2f);
  near(restart.rateTarget, 0);
  near(restart.pidOutput, .104f);
  near(restart.filteredPidOutput, restart.pidOutput);
  near(restart.filteredPidOutputDerivative, 0);

  // Tightening either live limit also bounds the previous B_loop filter state.
  assert(roll_pid_rate_limit_dps == 240 && pitch_pid_rate_limit_dps == 240);
  for (float sign : {1.f, -1.f}) {
    step(true, sign * 1.f, 0);
    roll_pid_rate_limit_dps = 10;
    pitch_pid_rate_limit_dps = 20;
    roll.updateAttitude(sign, 0, imu.dt, false);
    pitch.updateAttitude(sign, imu, false);
    near(roll.updateRate(0, imu.dt).rateTarget, sign * Units::toRadians(10.f));
    pitch.updateRate(imu, p);
    near(p.rateTarget, sign * Units::toRadians(20.f));
    roll_pid_rate_limit_dps = pitch_pid_rate_limit_dps = 240;
  }

  PitchIndiController indi;
  IndiPitchControlOutput out;
  imu = {};
  for (float sign : {1.f, -1.f}) {
    indi.updateAttitude(sign * .3f, imu, true);
    indi.updateRate(imu, 2000, out);
    near(out.q_ref, sign * 1.5f);
    near(out.delta_e_cmd, -sign * indi_pitch_rate_limit_rad_s * imu.dt);
    near(out.delta_e_hat, 0);
    indi.updateAttitude(sign * .301f, imu, false);
    indi.updateRate(imu, 4000, out);
    near(out.q_ref, sign * (1.505f + Units::toRadians(10.f)));
  }
  indi_pitch_angle_gain = 3;
  indi_pitch_ff_limit_dps = 4;
  indi_pitch_q_limit_dps = 30;
  for (float sign : {1.f, -1.f}) {
    indi.updateAttitude(sign * .1f, imu, true);
    indi.updateRate(imu, 2000, out);
    near(out.q_ref, sign * .3f);
    indi.updateAttitude(sign * .101f, imu, false);
    indi.updateRate(imu, 4000, out);
    near(out.q_ref, sign * (.303f + Units::toRadians(4.f)));
    indi.updateAttitude(sign * .3f, imu, false);
    indi.updateRate(imu, 6000, out);
    near(out.q_ref, sign * Units::toRadians(30.f));
  }
  indi_pitch_angle_gain = 5;
  indi_pitch_ff_limit_dps = 10;
  indi_pitch_q_limit_dps = 120;
  // At the reference airspeed the first small increment is not slew limited.
  assert(indi_pitch_increment_gain == .7f);
  for (float gain : {0.f, .35f, .7f, 1.f}) {
    indi_pitch_increment_gain = gain;
    imu.localAirspeed = 15.f;
    imu.ang_acc[1] = 1.f;
    indi.updateAttitude(0, imu, true);
    indi.updateRate(imu, 2000, out);
    near(out.delta_e_hat, 0);
    near(out.delta_e_cmd, -gain / indi_pitch_effectiveness);
  }
  indi_pitch_increment_gain = .7f;
  assert(indi_pitch_eff_ref_mps == 15.f);
  // With identical airspeed and acceleration error the increment scales as Vref^2.
  for (float ref : {10.f, 15.f, 17.5f, 20.f}) {
    indi_pitch_eff_ref_mps = ref;
    imu.localAirspeed = 15.f;
    indi.updateAttitude(0, imu, true);
    indi.updateRate(imu, 2000, out);
    near(out.delta_e_cmd, -.7f * ref * ref / (225.f * indi_pitch_effectiveness));
  }
  indi_pitch_eff_ref_mps = 15.f;
  imu = {};
  if (aircraftIsSingle()) return;

  RollFeedback feedback;
  feedback.valid = true;
  ControlSample sample;
  EquivalentRollController equivalent;
  EquivalentRollResult result{};
  for (float angle : {89.9f, 90.1f, -90.1f, 179.f, -179.f}) {
    for (float &a : feedback.angle) a = Units::toRadians(angle);
    sample.intent.targets.roll = Units::toRadians(-angle);
    equivalent.updateAttitude(sample, {}, feedback, true, result);
    equivalent.updateRate(imu, result);
    near(result.roll.equivalentRollAngle, Units::toRadians(angle));
    if (std::fabs(angle) == 179.f)
      near(result.roll.rateTarget, Units::toRadians(std::copysign(2.f, angle)));
  }

  SegmentedRollController segments;
  SegmentedRollControlOutput split{};
  for (float &a : feedback.angle) a = 0;
  for (float rate : {.2f, 0.f, -.2f}) {
    const bool valid = rate != 0;
    feedback.valid = valid;
    for (float &v : feedback.rate) v = rate;
    segments.updateAttitude(sample.intent.targets.segmentedRoll, feedback, imu, false, split);
    segments.updateRate(imu, split);
    assert(split.valid == valid);
    for (int i = 0; i < aircraftCount() - 1; ++i)
      near(split.pidOutputs[i], -.52f * rate);
  }
}

static void checkPitchKinematics() {
  using namespace ControlParameters;
  Kp_pitch_angle = 3.6f;
  Ki_pitch_angle = 0;
  B_loop_pitch = 1;
  PitchPidController pid;
  PitchIndiController indi;
  ImuFeedback imu;
  PitchPidControlOutput p;
  IndiPitchControlOutput i;
  auto check = [&](float angle, float pitch, float yawRate, float denominator) {
    imu.att[0] = Units::toRadians(angle);
    imu.ang_vel_filtered[2] = Units::toRadians(yawRate);
    pid.updateAttitude(Units::toRadians(pitch), imu, true);
    indi.updateAttitude(Units::toRadians(pitch), imu, true);
    pid.updateRate(imu, p);
    indi.updateRate(imu, 2000, i);
    const float coupling = yawRate * std::sin(imu.att[0]);
    const float qPid = (3.6f * pitch + coupling) / denominator;
    const float qIndi = (5.f * pitch + coupling) / denominator;
    assert(std::fabs(p.rateTarget - Units::toRadians(constrain(qPid, -240.f, 240.f))) < 1.e-5f);
    assert(std::fabs(i.q_ref - Units::toRadians(constrain(qIndi, -120.f, 120.f))) < 1.e-5f);
  };
  check(0, 3, 0, 1);
  check(45, 3, 2, .70710678f);
  for (float sign : {-1.f, 1.f}) {
    for (float roll : {60.f, 89.9f, 90.f, 90.1f, 135.f, 180.f}) {
      check(roll * sign, 3, 0, .5f);
      check(roll * sign, -3, 2, .5f);
    }
    check(90.f * sign, 0, 0, .5f);
    check(90.f * sign, 50.f * sign, 0, .5f);
  }
}

static void configureIntegralChecks() {
  using namespace ControlParameters;
  // Isolate I on every axis and build a non-zero history on both sides of the switch.
  Kp_roll_angle = Kp_pitch_angle = Kp_roll_rate = Kp_pitch_rate = 0;
  Kd_roll_rate = Kd_pitch_rate = Kff_roll_rate = Kff_pitch_rate = 0;
  Ki_roll_angle = Ki_pitch_angle = Ki_roll_rate = Ki_pitch_rate = Ki_yaw_rate = 1;
  B_loop_roll = B_loop_pitch = 1;
  Kp_FLAP_RATE = Kff_FLAP_RATE = 0;
  Ki_FLAP_RATE = configurationControlScale = Kp_Flap = 1;
  configurationAngle = 3;
  Trim_pitch_angle = 0;
  att[0] = att[1] = 0;
  ang_vel_filtered[0] = ang_vel_filtered[1] = ang_vel_filtered[2] = 0;
  radio_channel1_normalized = radio_channel2_normalized = radio_channel4_normalized = .5f;
  flight_mode = 1;
  pitch_controller = 0;
}

static void checkModeIntegrals() {
  using namespace ControlParameters;
  configureIntegralChecks();
  ControlSample frame;
  for (int segmented = 0; segmented <= (aircraftIsSingle() ? 0 : 1); ++segmented) {
    resetControlPipeline();
    roll_controller = segmented;
    publishPeerSamples(LinkSide::Both, {});
    auto step = [&](bool cleared) {
      nowUs += 2000;
      assert(publishStep(1, nowUs) == ControlWork::Stabilize);
      finishLocal(frame);
      auto check = [cleared](float value) { assert(cleared ? value == 0 : std::fabs(value) > 0); };
      check(pitchPidControlOutput.rateTarget);
      check(pitchPidControlOutput.pidOutput);
      check(yawRateControlOutput.integralTerm);
      if (!segmented) {
        check(equivalentRollControlOutput.rateTarget);
        check(equivalentRollControlOutput.pidOutput);
      }
      for (int i = 0; i < aircraftCount() - 1; ++i) {
        if (segmented) assert(configurationControlOutput.pidOutputs[i] == 0);
        else check(configurationControlOutput.pidOutputs[i]);
        if (segmented) {
          check(segmentedRollControlOutput.rateTarget[i]);
          check(segmentedRollControlOutput.pidOutputs[i]);
        }
      }
    };
    step(true);
    step(false);
    flight_mode = 0;
    updateFlightModeManager();
    assert(!processManual());
    assert(publishImuWork(1, nowUs) == ControlWork::Manual && processManual() && mixLatestControls(frame));
    configurationControlScale = 0;
    updateFlightModeManager();
    configurationControlScale = 1;
    flight_mode = 1;
    step(true);
    step(false);
    // Even a switch too brief for Manual to consume must invalidate all I terms.
    flight_mode = 0;
    updateFlightModeManager();
    assert(!processManual());
    flight_mode = 1;
    step(true);
    step(false);
  }
}

// Switching algorithms must not leak state or restart unrelated axes.
static void checkAlgorithmSwitches() {
  using namespace ControlParameters;
  configureIntegralChecks();
  resetControlPipeline();
  ControlSample frame;
  assert(!mixLatestControls(frame));
  assert(currentFlightMode == MANUAL_MODE && previousFlightMode == MANUAL_MODE);
  assert(!pitchIndiControlOutput.isValid && pitchPidControlOutput.pidOutput == 0);
  assert(!segmentedRollControlOutput.selected && equivalentRollControlOutput.pidOutput == 0);
  assert(yawRateControlOutput.integralTerm == 0 && throttleControlOutput.integralTerm == 0);
  roll_controller = 0;
  publishPeerSamples(LinkSide::Both, {});
  auto step = [&] {
    nowUs += 2000;
    assert(publishStep(1, nowUs) == ControlWork::Stabilize);
    finishLocal(frame);
  };
  step();
  step();
  assert(pitchPidControlOutput.rateTarget > 0 && equivalentRollControlOutput.rateTarget > 0);
  const float yawBefore = yawRateControlOutput.integralTerm;
  const float rollBefore = equivalentRollControlOutput.rateTarget;
  // PID -> INDI -> PID before the next IMU publication.
  pitch_controller = 1;
  updateFlightModeManager();
  pitch_controller = 0;
  step();
  assert(controlModeChanged && pitchPidControlOutput.rateTarget == 0 && !pitchIndiControlOutput.isValid);
  assert(equivalentRollControlOutput.rateTarget > rollBefore && yawRateControlOutput.integralTerm > yawBefore);
  step();
  assert(pitchPidControlOutput.rateTarget > 0);
  // Disabling yaw I must leave the rate history and other axes intact.
  Ki_yaw_rate = 0;
  step();
  assert(yawRateControlOutput.integralTerm == 0);
  Ki_yaw_rate = 1;
  step();
  assert(std::fabs(yawRateControlOutput.integralTerm - yawBefore) < 1.e-6f);
  if (aircraftIsSingle()) return;

  for (int segmented : {0, 1}) {
    auto rollRate = [&] { return segmented ? segmentedRollControlOutput.rateTarget[0]
                                          : equivalentRollControlOutput.rateTarget; };
    roll_controller = segmented;
    step();
    if (segmented) assert(rollRate() == 0);
    step();
    assert(rollRate() > 0);
    const auto old = frame;
    const float pitchBefore = pitchPidControlOutput.rateTarget;
    assert((configurationControlOutput.pidOutputs[0] != 0) == !segmented);
    roll_controller = !segmented;
    updateFlightModeManager();
    roll_controller = segmented;
    step();
    assert(controlModeChanged && frame.rollEpoch != old.rollEpoch && frame.modeEpoch == old.modeEpoch);
    assert(frame.pitchEpoch == old.pitchEpoch && frame.throttleEpoch == old.throttleEpoch);
    assert(rollRate() == 0 && pitchPidControlOutput.rateTarget > pitchBefore);
    assert(configurationControlOutput.pidOutputs[0] == 0);
    step();
    assert(!controlModeChanged && rollRate() > 0);
    assert((configurationControlOutput.pidOutputs[0] != 0) == !segmented);
  }
  roll_controller = 0;
  step();
  assert(configurationControlOutput.pidOutputs[0] == 0);
  step();
  assert(configurationControlOutput.pidOutputs[0] > 0);
  configurationControlScale = 0;
  step();
  assert(configurationControlOutput.pidOutputs[0] == 0);
  configurationControlScale = 1;
  step();
  assert(configurationControlOutput.pidOutputs[0] == 0);
  step();
  assert(configurationControlOutput.pidOutputs[0] > 0);
}

static void checkAirspeedCadence() {
  using Action = AirspeedSchedule::Action;
  static_assert(AirspeedSamplePeriodUs == 5000u && AirspeedPublishPeriodUs == 20000u);
  for (uint32_t step : {5000u, 2000u}) {
    AirspeedSchedule schedule;
    AirspeedFilter filter;
    unsigned reads = 0, publications = 0;
    float expected = 0, sum = 0;
    unsigned count = 0;
    uint32_t previous = 0;
    for (uint32_t t = 0; t < 10000000u; t += step) {
      const auto action = schedule.poll(t);
      if (action == Action::Wait) continue;
      assert(t == ((reads * 5000u + step - 1) / step) * step);
      // Non-constant measurements ensure all four low-pass updates are used.
      const float value = 10.f + float(reads % 4);
      const float dt = (t - previous) * 1.e-6f;
      const float pa = 0.6125f * value * value;
      expected = reads ? expected + dt / (1.f / (4.f * PI) + dt) * (pa - expected) : pa;
      sum += expected;
      ++count;
      previous = t;
      ++reads;
      const uint32_t stamp = 0xffff9000u + t;
      filter.update({stamp, value, true}, stamp, 2.f);
      if (action != Action::Publish) continue;
      assert(t == publications * 20000u);
      const auto sample = filter.publish();
      assert(sample.timeUs == stamp && sample.valid);
      assert(sample.intervalUs == (publications ? 20000u : 0u));
      assert(std::fabs(sample.value - std::sqrt(sum / count / .6125f)) < 1.e-5f);
      sum = 0;
      count = 0;
      ++publications;
    }
    assert(reads == 2000 && publications == 500);
  }
  AirspeedSchedule delayed;
  assert(delayed.poll(0) == Action::Publish);
  assert(delayed.poll(65000) == Action::Publish); // never replay missed releases
  assert(delayed.poll(65000) == Action::Wait);
  assert(delayed.poll(70000) == Action::Filter && delayed.poll(80000) == Action::Publish);
  // The schedule stays in phase across uint32_t wrap.
  for (uint64_t t = 1000000000; t <= 4000000000ULL; t += 1000000000)
    assert(delayed.poll(uint32_t(t)) == Action::Publish);
  for (uint64_t t = 4294960000ULL; t <= 4294980000ULL; t += 5000)
    assert(delayed.poll(uint32_t(t)) == (t % 20000 == 0 ? Action::Publish : Action::Filter));

  AirspeedFilter filter;
  assert(filterAndPublish(filter, {0, 8, true}, 0, 2.f).valid);
  filter.update({5000, 12, true}, 5000, 2.f);
  filter.update({10000, 0, false}, 10000, 2.f);
  filter.update({15000, 21, true}, 15000, 2.f);
  auto sample = filterAndPublish(filter, {20000, 21, true}, 20000, 2.f);
  assert(sample.valid && std::fabs(sample.value - 21.f) < 1.e-5f && !sample.intervalUs);
  sample = filterAndPublish(filter, {40200, 21, true}, 40200, 2.f);
  assert(sample.intervalUs == 20200);
  sample = filterAndPublish(filter, {60000, 0, false}, 60000, 2.f);
  assert(!sample.valid && !sample.intervalUs);
  sample = filterAndPublish(filter, {80000, 9, true}, 80000, 2.f);
  assert(sample.valid && std::fabs(sample.value - 9.f) < 1.e-5f && !sample.intervalUs);
}

static void checkAirspeedFilter() {
  static_assert(AirspeedPublishPeriodUs == 20000u);
  AirspeedFilter pressure;
  pressure.updatePressure({0, -6.f, true}, 0, 2.f);
  pressure.updatePressure({5000, 6.f, true}, 5000, 2.f);
  auto negative = pressure.publish();
  assert(negative.valid && negative.value == 0.f); // No rectification before filtering.
  assert(!pressure.publish().valid);
  pressure.updatePressure({10000, 25.f, true}, 10000, 2.f);
  pressure.updatePressure({15000, NAN, true}, 15000, 2.f);
  assert(!pressure.publish().valid);
  pressure.updatePressure({20000, 61.25f, true}, 20000, 2.f);
  auto first = pressure.publish();
  assert(first.valid && first.intervalUs == 0 && std::fabs(first.value - 10.f) < 1.e-5f);
  pressure.updatePressure({25000, 61.25f, true}, 25000, 2.f);
  pressure.updatePressure({30000, -3.f, true}, 30000, 0.f);
  assert(pressure.publish().value == 0.f); // Bypass uses only the latest sample.
  pressure.updatePressure({35000, -7000.f, true}, 35000, 2.f);
  assert(!pressure.publish().valid);
  AirspeedFilter filter;
  uint32_t t = 0xfffff000u;
  auto read = [&](float value, bool valid = true, uint32_t age = 0, float hz = 2.f) {
    const auto result = filterAndPublish(filter, {t, value, valid}, t + age, hz);
    assert(result.timeUs == t);
    t += AirspeedPublishPeriodUs;
    return result;
  };
  auto sample = read(5.f);
  assert(sample.valid && std::fabs(sample.value - 5.f) < 1.e-5f && !sample.intervalUs);
  sample = read(15.f); // Includes micros() wrap.
  const float alpha = .02f / (.02f + 1.f / (4.f * PI));
  assert(sample.valid && sample.intervalUs == 20000);
  assert(std::fabs(sample.value - std::sqrt(25 + 200 * alpha)) < 1.e-5f);
  assert(read(0, true, 100000).valid);
  assert(!read(12, true, 100001).valid);
  assert(std::fabs(read(22).value - 22.f) < 1.e-5f);
  assert(!read(18, false).valid); // Explicit invalid feedback (e.g. calibration).
  assert(!read(-1).valid && !read(101).valid);
  assert(!read(NAN).valid && !read(INFINITY).valid);
  assert(!read(7, true, 0, NAN).valid);
  assert(!read(7, true, 0, 21).valid);
  sample = read(0);
  assert(sample.valid && sample.value == 0 && !sample.intervalUs);
  assert(std::fabs(read(25, true, 0, 0).value - 25.f) < 1.e-5f);
  t += 1000000;
  sample = read(7);
  assert(sample.valid && std::fabs(sample.value - 7.f) < 1.e-5f && !sample.intervalUs);
  assert(!filterAndPublish(filter, {sample.timeUs, 5, true}, sample.timeUs, 2.f).valid);
}

static void checkMissingPressure() {
  using namespace ControlParameters;
  airspeed_min = 8;
  airspeed_max = 22;
  Kp_airspeed = .04f;
  Ki_airspeed = .01f;
  throttle_cruise = .5f;
  for (unsigned missing = 1; missing <= 4; ++missing) {
    AirspeedFilter sensor;
    ThrottleController controller;
    uint32_t t = 0xffb20000u;
    auto window = [&](unsigned skip) {
      for (unsigned i = 1; i <= 4; ++i) {
        t += AirspeedSamplePeriodUs;
        const bool miss = !skip || i == skip;
        sensor.updatePressure({t, miss ? NAN : 88.2f, !miss, miss}, t, 2.f);
      }
      return sensor.publish();
    };
    auto control = [&](const AirspeedSample &a) { return controller.update(.5f, true, 1, a); };
    auto out = control(window(5));
    assert(out.speedControlActive && !out.integralTerm);
    for (unsigned i = 1; i <= 250; ++i) {
      const auto a = window(5);
      assert(a.flat2s == (i > 100));
      out = control(a);
    }
    const auto partial = window(missing);
    assert(partial.valid && !partial.held && partial.intervalUs == 20000);
    assert(partial.timeUs == t - (missing == 4 ? 5000 : 0));
    assert(control(partial).integralTerm > out.integralTerm);
    const auto normal = window(5);
    out = control(normal);
    assert(out.integralTerm > .14f);
    for (unsigned i = 0; i < 50; ++i) {
      const auto held = window(0);
      assert(held.valid && held.held && !held.intervalUs && held.timeUs == normal.timeUs);
      const auto steady = control(held);
      assert(steady.speedControlActive && steady.throttleCommand == out.throttleCommand);
      assert(steady.integralTerm == out.integralTerm);
    }
    const auto expired = window(0);
    assert(!expired.valid && !expired.held);
    out = control(expired);
    assert(!out.speedControlActive && out.throttleCommand == .5f && !out.integralTerm);
    const auto fresh = window(5);
    assert(fresh.valid && !fresh.flat2s && !fresh.intervalUs);
    out = control(fresh);
    assert(out.speedControlActive && !out.integralTerm);
    const auto held = window(0);
    assert(control(held).speedControlActive);
    assert(!controller.update(.5f, true, 2, held).speedControlActive);
    assert(!controller.update(.5f, true, 2, held).speedControlActive);
    assert(controller.update(.5f, true, 2, window(5)).speedControlActive);
    assert(controller.update(0.f, true, 2, window(0)).throttleCommand == 0.f);
    assert(!controller.update(.5f, true, 2, window(0)).speedControlActive);
    assert(controller.update(.5f, true, 2, window(5)).speedControlActive);
    sensor.updatePressure({t + 5000, 0.f, false}, t + 5000, 2.f);
    assert(!sensor.publish().valid); // Zero calibration is not a missed I2C read.
  }
}

static void checkThrottleHandover() {
  using namespace ControlParameters;
  AirspeedSample received{};
  ControlSnapshots::publishAirspeed({1, 1.f, true, 0});
  assert(ControlSnapshots::latestAirspeed().valid);
  resetControlPipeline();
  assert(!ControlSnapshots::latestAirspeed().valid);
  assert(!ControlSnapshots::takeAirspeed(received));
  flight_mode = airspeed_control_enabled = 1;
  airspeed_min = 8;
  airspeed_max = 22;
  Kp_airspeed = .04f;
  Ki_airspeed = .01f;
  throttle_cruise = .5f;
  ControlSample frame;
  auto step = [&](uint32_t ms, float stick) {
    nowUs = ms * 1000;
    radio_channel3_normalized = 2 * stick - 1;
    assert(publishStep(1, nowUs) == ControlWork::Stabilize);
    finishLocal(frame);
  };
  AirspeedFilter sensor;
  airspeed_lpf_hz = 2.f;
  auto air = [&](float v, bool valid = true, uint32_t age = 0u) {
    const auto revision = frame.revision;
    const auto sample = filterAndPublish(sensor, {nowUs - age, v, valid}, nowUs, airspeed_lpf_hz);
    // A newer result, including an invalid one, replaces any unconsumed sample.
    ControlSnapshots::publishAirspeed({nowUs - 1, 42.f, true, 0});
    ControlSnapshots::publishAirspeed(sample);
    assert(ControlSnapshots::takeAirspeed(received));
    assert(received.timeUs == sample.timeUs && received.valid == sample.valid);
    assert(received.value == sample.value && received.intervalUs == sample.intervalUs);
    assert(FlightTasks::airspeed(received));
    assert(!ControlSnapshots::takeAirspeed(received));
    assert(!processStabilize() && !processManual() && !mixLatestControls(frame, &revision));
  };
  auto check = [&](float command, bool active) {
    assert(mixLatestControls(frame));
    assert(throttleControlOutput.speedControlActive == active);
    assert(std::fabs(throttleControlOutput.throttleCommand - command) < 1.e-6f);
    assert(throttleControlOutput.integralTerm == 0);
  };
  step(60, 0);
  air(17.8f);
  check(0, false);
  step(62, .7f);
  check(.7f, false); // no fresh controller output after leaving idle
  step(78, .8f);
  check(.8f, false);
  step(80, .8f);
  air(17.8f);
  check(.556f, true);
  // No P or I calculation in Mixer, even if the stick changed since the last sample.
  step(82, .6f);
  check(.556f, true);
  assert(std::fabs(throttleControlOutput.airspeedTarget - 19.2f) < 1.e-5f);
  step(100, .8f);
  air(17.8f);
  for (int i = 0; i < 10; ++i) {
    assert(mixLatestControls(frame));
    assert(std::fabs(throttleControlOutput.integralTerm - .00028f) < 1.e-7f);
  }
  flight_mode = 0;
  updateFlightModeManager();
  assert(!processManual());
  assert(publishImuWork(1, nowUs) == ControlWork::Manual && processManual());
  assert(mixLatestControls(frame));
  check(.8f, false);
  flight_mode = 1;
  step(102, .8f);
  check(.8f, false);
  step(120, .8f);
  air(17.8f);
  check(.556f, true);
  step(140, .8f);
  air(17.8f, false);
  check(.8f, false);
  step(160, .8f);
  air(0);
  check(1, true);
  assert(throttleControlOutput.filteredAirspeed == 0);
  // Recovery with nonzero unsaturated error seeds feedback without integrating the outage.
  step(180, .8f);
  air(0, false);
  step(200, .8f);
  air(17.8f);
  check(.556f, true);
  step(220, .8f);
  air(17.8f);
  assert(mixLatestControls(frame));
  assert(std::fabs(throttleControlOutput.integralTerm - .00028f) < 1.e-7f);

  // Only the periodic sensor task invalidates feedback. The last PI output
  // remains unchanged until the invalid publication is consumed.
  step(340, .8f);
  assert(mixLatestControls(frame) && throttleControlOutput.speedControlActive);
  air(7.f, true, 100001);
  check(.8f, false);
  step(360, .5f);
  air(7.f);
  check(.82f, true);
  for (unsigned t = 380; t < 2220; t += 20) {
    step(t, .5f);
    air(7.f, false);
    check(.5f, false);
  }
  step(2220, .5f);
  check(.5f, false);
  air(21.f);
  check(.26f, true);
  assert(std::fabs(throttleControlOutput.filteredAirspeed - 21.f) < 1.e-5f);
  step(2240, .5f);
  air(21.f);
  assert(mixLatestControls(frame));
  assert(std::fabs(throttleControlOutput.integralTerm + .0012f) < 1.e-7f);
  // An invalid sample after another long gap cannot re-enable the loop.
  step(4240, .5f);
  air(0.f, false);
  check(.5f, false);
  step(4260, .5f);
  air(7.f);
  check(.82f, true);
}

static void checkIbsActuator() {
  using namespace ControlParameters;
  assert(ibs_roll_servo_delay_ms == 10 && ibs_roll_servo_tau_ms == 15);
  AileronActuatorModel servo;
  float position[3]{}, command[3] = {0.f, .1f, -.1f};
  const uint32_t start = 0xfffff000u;
  for (int i=0; i<=5; ++i) {
    servo.update(start+2000*i, .002f, position, command);
    if (i<5) assert(position[1] == 0.f);
  }
  assert(std::fabs(position[1] - .1f*(1.f-expf(-2.f/15.f))) < 1.e-7f);
  ibs_roll_servo_delay_ms = ibs_roll_servo_tau_ms = 0.f;
  servo.update(start+12000, .002f, position, command);
  assert(std::fabs(position[1]-.1f)<1.e-7f);
  ibs_roll_servo_delay_ms = ibs_roll_delay_max_ms;
  AileronActuatorModel history;
  for (unsigned i=0; i<=2*ibs_roll_delay_max_ms+5; ++i) {
    command[1]=.001f*(i+1);
    history.update(start+500*i, .0005f, position, command);
    const float expected = i<2*ibs_roll_delay_max_ms ? 0.f : .001f*(i+1-2*ibs_roll_delay_max_ms);
    assert(std::fabs(position[1]-expected)<1.e-7f);
  }
  ibs_roll_servo_delay_ms = 10;
  ibs_roll_servo_tau_ms = 15;
}

static void checkRollIbs() {
  // TD returns its old state. Under a constant step r=0.1, the first two
  // integration steps have a known solution for both sample periods.
  for (const float dt : {0.002f, 0.005f}) {
    TrackingDifferentiator td;
    auto first = td.step(.2f, .1f, dt);
    assert(first.value == 0 && first.derivative == 0);
    auto second = td.step(.2f, .1f, dt);
    assert(second.value == 0 && std::fabs(second.derivative - .1f*dt) < 1e-8f);
    auto third = td.step(.2f, .1f, dt);
    assert(std::fabs(third.value - .1f*dt*dt) < 1e-10f);
    for (int k=0; k<2000; ++k) td.step(.2f, .1f, dt);
    assert(std::fabs(td.value()-.2f)<1e-6f);

    // In fhan's linear region the initial acceleration is error/h^2.
    // Both states still advance by dt, independent of the prediction horizon.
    td.reset(0);
    td.step(.01f, 5.0f, dt, .1f);
    const auto next = td.step(.01f, 5.0f, dt, .1f);
    assert(std::fabs(next.derivative-dt)<1e-8f);
    assert(std::fabs(td.value()-dt*dt)<1e-10f);
    for (int k=0; k<1000; ++k) td.step(.01f, 5.0f, dt, .1f);
    assert(std::fabs(td.value()-.01f)<1e-6f);
  }

  ControlParameters::roll_controller = 2;
  ControlParameters::flight_mode = 1;
  if (aircraftCount() != 3) {
    assert(readControlIntent({},true).roll == RollController::EquivalentPid);
    return;
  }
  ControlSample sample{};
  sample.intent = readControlIntent({},true);
  assert(sample.intent.roll == RollController::Ibs);
  // Invert the first unbounded step. Test both nonzero segment demands and
  // zero-sum servo angles with unequal control effectiveness.
  using namespace ControlParameters;
  checkIbsActuator();
  {
    RollIbsControlOutput angles{};
    angles.valid = true;
    angles.deflectionRad[1] = Units::toRadians(6);
    angles.deflectionRad[2] = -angles.deflectionRad[1];
    const float originalUp=ibs_roll_up_deg, originalDown=ibs_roll_down_deg;
    // Each direction is normalized by its own measured angular travel.
    auto checkTravel = [&](float down, float up) {
      const auto v = mixIbsRoll(angles);
      assert(std::fabs(v.aircraft[1].left-down)<1.e-6f && std::fabs(v.aircraft[2].left+up)<1.e-6f);
    };
    checkTravel(.25f,.5f);
    ibs_roll_up_deg=8.f;
    checkTravel(.25f,.75f);
    ibs_roll_down_deg=12.f;
    checkTravel(.5f,.75f);
    ibs_roll_up_deg=originalUp;
    ibs_roll_down_deg=originalDown;
    const auto rate = ibs_roll_rate_limit_rad_s;
    ibs_roll_rate_limit_rad_s = 1.f;
    IbsAllocator limited;
    angles.increment[0] = angles.increment[1] = 100.f;
    limited.update(sample,angles);
    assert(std::fabs(angles.deflectionRad[1]-sample.imu.dt)<1.e-6f);
    assert(std::fabs(angles.deflectionRad[2]+sample.imu.dt)<1.e-6f);
    ibs_roll_rate_limit_rad_s = rate;
  }
  assert(ibs_roll_increment_gain == .2f && ibs_roll_eff_ref_mps == 15.f);
  assert(ibs_roll_segment_length_m == 1.5f);
  assert(ibs_roll_eff == -233.68124f);
  airspeed_min = 10.f;
  airspeed_max = 20.f;
  sample.rollAirspeed = 10.f;
  for (float gain : {0.f, .2f, .4f, 1.f}) {
    ibs_roll_increment_gain = gain;
    IbsAllocator allocator{};
    RollIbsControlOutput demand{};
    demand.increment[0] = 1;
    demand.increment[1] = -.5f;
    allocator.update(sample,demand);
    const float a = -103.85833f*demand.deflectionRad[0];
    const float b = -103.85833f*demand.deflectionRad[1];
    const float c = -103.85833f*demand.deflectionRad[2];
    assert(std::fabs(demand.deflectionRad[0]+demand.deflectionRad[1]+demand.deflectionRad[2])<1e-7f);
    assert(std::fabs(a-b - 1.5f*gain)<1e-6f);
    assert(std::fabs(c-a + .75f*gain)<1e-6f);
  }
  ibs_roll_increment_gain = .2f;
  auto verifySchedule = [&](float actual, float bounded, float length = 1.5f) {
    ibs_roll_segment_length_m = length;
    sample.rollAirspeed = actual;
    IbsAllocator allocator;
    RollIbsControlOutput demand{};
    demand.increment[0] = 1.f;
    demand.increment[1] = -.5f;
    allocator.update(sample,demand);
    const float ratio = bounded/ibs_roll_eff_ref_mps;
    const float a = ibs_roll_eff * demand.deflectionRad[0]*ratio*ratio;
    const float b = ibs_roll_eff * demand.deflectionRad[1]*ratio*ratio;
    const float c = ibs_roll_eff * demand.deflectionRad[2]*ratio*ratio;
    assert(std::fabs(a-b - length*.2f) < 1.e-6f && std::fabs(c-a + length*.1f) < 1.e-6f);
    assert(std::fabs(demand.deflectionRad[0]+demand.deflectionRad[1]+demand.deflectionRad[2])<1.e-7f);
  };
  verifySchedule(10.f,10.f,.75f);
  verifySchedule(15.f,15.f,2.f);
  verifySchedule(8.f,10.f);
  verifySchedule(15.f,15.f);
  verifySchedule(21.f,20.f);
  verifySchedule(0.f,15.f); // missing sample
  airspeed_min = 12.f; airspeed_max = 18.f;
  ibs_roll_eff_ref_mps = 17.f;
  const float oldEff = ibs_roll_eff;
  ibs_roll_eff *= .8f;
  verifySchedule(11.f,12.f);
  verifySchedule(19.f,18.f);
  airspeed_min = 19.f;
  verifySchedule(12.f,17.f);
  ibs_roll_eff = oldEff;
  ibs_roll_eff_ref_mps = 15.f;
  airspeed_min = 10.f; airspeed_max = 20.f;
  sample.rollAirspeed = 10.f;
  // With both references at rest, isolate the rate-error term before allocation.
  {
    RollIbsController rateCheck;
    RollIbsControlOutput result;
    auto input = sample;
    for (auto &d : input.peers.dynamics) d = {0,0,input.linkUs,true};
    auto zero = readRollFeedback(input.imu, input.peers);
    rateCheck.update(input,zero,true,result);
    assert(result.valid && result.increment[0]==0);
    input.linkUs += 2000;
    input.sampleUs += 2000;
    for (float &rate : zero.rate) rate = .1f;
    rateCheck.update(input,zero,false,result);
    assert(result.valid);
    for (float delta : result.increment) assert(std::fabs(delta + 2.4f)<1e-6f);
  }
  sample.intent.targets.segmentedRoll[0] = sample.intent.targets.segmentedRoll[1] = .1f;
  RollIbsController ibs;
  RollIbsControlOutput out;
  const auto feedback = readRollFeedback(sample.imu, sample.peers);
  ibs.update(sample,feedback,true,out);
  assert(out.selected && !out.valid); // legacy state frame
  for (int k=0; k<100; ++k) {
    sample.sampleUs = sample.linkUs = 0xfffff000u + k*2000u;
    for (auto &d : sample.peers.dynamics) d = {0,0,sample.linkUs,true};
    ibs.update(sample,feedback,false,out);
    assert(out.valid);
    if (k==0) assert(out.deflectionRad[0]==0 && out.deflectionRad[1]==0);
  }
  auto roll = mixIbsRoll(out);
  assert(roll.aircraft[1].left > 0 && roll.aircraft[2].left < 0);
  assert(roll.aircraft[1].left == roll.aircraft[1].right);
  assert(std::fabs(roll.aircraft[0].left)<1e-6f);
  assert(out.estimatedRad[1] > 0 && out.estimatedRad[2] < 0);
  sample.peers.dynamics[0].receivedUs -= 10001;
  ibs.update(sample,feedback,false,out);
  assert(!out.valid && out.selected && mixIbsRoll(out).aircraft[1].left == 0);
  sample.peers.dynamics[0].receivedUs = sample.linkUs;
  ibs.update(sample,feedback,false,out);
  assert(out.valid && out.angleRef[0] == 0 && out.estimatedRad[1] == 0);
  sample.imu.dt = 0;
  ibs.update(sample,feedback,false,out);
  assert(!out.valid);

  // The 1 -> 2 -> 1 transitions must restart both controller histories.
  resetControlPipeline();
  AircraftPeerState peers{};
  ControlSample frame{};
  uint32_t epoch = 0;
  for (int mode : {1,2,1,2,0}) {
    nowUs += 2000;
    ang_vel_filtered[0] = .25f;
    for (auto &d : peers.dynamics) d = {0,0,nowUs,true};
    publishPeerSamples(LinkSide::Both,peers);
    ControlParameters::roll_controller = mode;
    assert(publishStep(0,nowUs)==ControlWork::Stabilize && processStabilize());
    assert(mixLatestControls(frame) && frame.rollEpoch != epoch);
    epoch = frame.rollEpoch;
    assert(rollIbsControlOutput.selected == (mode==2));
    assert(rollIbsControlOutput.valid == (mode==2));
    assert((rollDampingControlOutput.dampingCommand==0) == (mode==2));
    for (int i : {0,1}) assert(slaveCommands[i].suppressRollDamping == (mode==2));
    assert(segmentedRollControlOutput.selected == (mode==1));
    if (mode==2) assert(equivalentRollControlOutput.pidOutput==0);
  }
  std::puts("OK three-aircraft IBS: TD, allocation, freshness, rollover, reset and switching");
}

// 模拟切换时残留的等效控制量，逐一检查副翼和从机俯仰指令的隔离。
static void checkMixerIgnoresEquivalentOutputs() {
  const auto savedRoll = equivalentRollControlOutput;
  const auto savedConfig = configurationControlOutput;
  const auto savedStrategy = mixerStrategyCommand;
  for (float strategy : {1.f, 0.f, -1.f}) {
    mixerStrategyCommand = strategy;
    auto mix = [] {
      commands = {};
      mixMasterCommands();
      generateSlaveCommand();
    };
    equivalentRollControlOutput = {};
    configurationControlOutput = {};
    mix();
    const auto baseline = commands;
    equivalentRollControlOutput.pidOutput = .35f;
    equivalentRollControlOutput.filteredPidOutput = .23f;
    configurationControlOutput.pidOutputs[0] = .7f;
    configurationControlOutput.pidOutputs[1] = -.4f;
    mix();
    assert(!std::memcmp(&baseline, &commands, sizeof(commands)));
    for (int i = 0; i < 2; ++i) assert(slaveCommands[i].target.pitch == targets.pitch);
  }
  mixerStrategyCommand = savedStrategy;
  equivalentRollControlOutput = savedRoll;
  configurationControlOutput = savedConfig;
  commands = {};
  mixMasterCommands();
  generateSlaveCommand();
}

static void checkConfigurationRouting() {
  if (aircraftCount() != 3) return;
  using namespace ControlParameters;
  flight_mode = 1;
  configurationAngle = 3;
  maxRoll = 20;
  radio_channel1_normalized = .5f;
  Kp_Flap = 3;
  Kp_FLAP_RATE = .2f;
  Ki_FLAP_RATE = .1f;
  Kff_FLAP_RATE = .1f;
  att[0] = .02f;
  ang_vel_filtered[0] = .1f;
  AircraftPeerState peers{};
  peers.attitude[0][0] = .14f;
  peers.attitude[1][0] = -.09f;
  peers.rollRate[0] = -.2f;
  peers.rollRate[1] = .25f;
  for (int pitch : {0,1}) {
    pitch_controller = pitch;
    for (int mode : {0,1,2}) {
      roll_controller = mode;
      ControlCycleOutput reference[32]{};
      for (int scale : {0,1}) {
        resetControlPipeline();
        configurationControlScale = scale;
        ControlSample frame;
        for (int n=0;n<32;++n) {
          nowUs += 2000;
          for (auto &d : peers.dynamics) d = {0,0,nowUs,true};
          publishPeerSamples(LinkSide::Both,peers);
          assert(publishStep(n,nowUs) == ControlWork::Stabilize);
          finishLocal(frame);
          const auto &cfg = configurationControlOutput;
          assert(std::fabs(cfg.measuredAngles[0] - .12f) < 1.e-6f);
          assert(std::fabs(cfg.measuredRates[0] + .3f) < 1.e-6f);
          if (mode == 2) assert(rollIbsControlOutput.valid);
          if (mode == 1) assert(segmentedRollControlOutput.valid);
          for (int k=0;k<2;++k) {
            assert(std::fabs(frame.intent.targets.segmentedRoll[k] - Units::toRadians(k ? 7.f : 13.f)) < 1.e-6f);
            if (mode || !scale) {
              assert(!cfg.pidOutputs[k] && !cfg.rateTargets[k] && !cfg.angleErrors[k]);
            } else {
              assert(cfg.pidOutputs[k] && cfg.rateTargets[k] && cfg.angleErrors[k]);
            }
          }
          if (mode && n == 31) checkMixerIgnoresEquivalentOutputs();
          if (!scale) reference[n] = commands;
          else if (mode) {
            assert(!std::memcmp(&reference[n],&commands,sizeof(commands)));
          } else {
            assert(reference[n].local.aileron1 != commands.local.aileron1);
          }
        }
      }
    }
  }
  std::puts("OK equivalent-only configuration, 2 pitch x 3 roll modes, 0/1 scale, retained 13/7 deg targets");
}

int main(int argc, char **argv) {
  extern int runCanFd();
  if (argc == 1) return runCanFd();
  checkFlexibleServoDelay();
  checkFlexibleThrottle();
  checkIndiDelay();
  assert(argc == 2);
  aircraftIdParameter = !std::strcmp(argv[1], "master") ? 1 : (!std::strcmp(argv[1], "left") ? 2 : 3);
  activateAircraftConfiguration();
  resetInteraircraftLinks();
  assert(beginInteraircraftLinks());
  FrameRx::enableNotifications();
  if (aircraftId() == 1 && !aircraftIsSingle()) checkRollStartup();
  if (aircraftId() == 1) master(); else slave(aircraftIsLeft());
  // Quiescent reset must forget all gates, subscribers and cached outputs.
  resetControlPipeline();
  ControlSample frame;
  assert(!mixLatestControls(frame));
  ControlParameters::flight_mode = 1;
  const float savedRate = ang_vel_filtered[0];
  ang_vel_filtered[0] = .25f;
  const auto work = publishStep(0, 0);
  ang_vel_filtered[0] = savedRate;
  if (work == ControlWork::Manual) assert(aircraftId() != 1 && processManual());
  else assert(work == ControlWork::Stabilize && processStabilize());
  assert(mixLatestControls(frame) && frame.sequence == 1);
  assert(equivalentRollControlOutput.equivalentRollRate == (aircraftIsSingle() ? .25f : 0.f));
  assert(mixLatestControls(frame));
  if (aircraftId() == 1) checkIndividualIntegrals();
  if (aircraftId() == 1) checkRadioAndImuTriggers();
  if (aircraftId() == 1) checkPitchTransitions();
  if (aircraftId() == 1) checkCascadeTiming();
  if (aircraftId() == 1) {
    checkControllerHistory();
    checkPitchKinematics();
    checkModeIntegrals();
    checkAlgorithmSwitches();
    checkAirspeedCadence();
    checkAirspeedFilter();
    checkMissingPressure();
    checkThrottleHandover();
    checkRollIbs();
    checkConfigurationRouting();
  }
  assert(!criticalDepth);
  std::printf("OK count=%d role=%s\n", aircraftCount(), argv[1]);
}
