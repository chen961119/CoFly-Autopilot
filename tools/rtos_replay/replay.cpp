#include <Arduino.h>
#include <FreeRTOS.h>
#include <cstdio>
#include <cmath>
#include "../teensy_hitl/plants/flexible/ElevatorServo.h"
#include "config/aircraft_config.h"
#include "control/control_modes.h"
#include "control/controller_instances.h"
#include "control/control_pipeline.h"
#include "control/control_output.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "parameters/control_parameters.h"
#include "sensors/sensor_processing.h"

float radio_channel1_normalized, radio_channel2_normalized, radio_channel3_normalized;
float radio_channel4_normalized, radio_channel5_normalized, radio_channel6_normalized;
float radio_channel7_normalized, radio_channel8_normalized = 1;
float ang_vel[3], ang_vel_filtered[3], ang_acc[3], acc[3], dt = 0.002f;
float imuGyro[3], imuAccel[3];
void initializeAngularAccelerationFilters(float) {}
int32_t pwm_servo3_min_us = 1000, pwm_servo3_max_us = 2000;
int32_t pwm_channel3_rev = 1, pwm_channel3_mode = 0;
float pwm_channel3_trim = 1500;
float invSqrt(float x) { return 1 / std::sqrt(x); }
float keeppositive(float x) { return x > 0 ? x : 0; }
void displayFlightModeIndicators(FlightMode) {}
bool airspeedValid() { return true; }
bool deviceRebootPending() { return false; }
bool parameterRebootRequired() { return false; }
bool queueDiagnosticOutput(const char *, size_t) { return true; }
void pollRadioInput() {}

static void append(Stream &port, const std::vector<uint8_t> &frame) {
  port.rx.insert(port.rx.end(), frame.begin(), frame.end());
}

static void finishLocal(ControlSample &frame) {
  assert(processLocalRoll());
  assert(processPitch());
  // A tick can fall before yaw completes. It must not consume any controller.
  assert(mixLatestControls(frame));
  assert(processYaw());
}

static void master() {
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
    assert(!publishControlSample(n, nowUs));
    ang_vel_filtered[0] = 42; // A later sensor write must not change the snapshot.
    assert(processPitch());
    assert(processYaw());
    assert(processLocalRoll());
    assert(!processPitch() && !processYaw() && !processLocalRoll());
    if (!aircraftIsSingle()) {
      peers.rollRate[0] = 1;
      assert(!publishPeerSamples(EquivalentRollGate::Left, peers));
      peers.rollRate[0] = 2;
      assert(!publishPeerSamples(EquivalentRollGate::Left, peers));
      assert(!processEquivalentRoll());
      peers.rollRate[1] = 1;
      assert(publishPeerSamples(EquivalentRollGate::Right, peers));
      assert(processEquivalentRoll() && !processEquivalentRoll());
    }
    if (n % 10 == 0) assert(processAirspeed({nowUs, 15.f, true}));
    assert(mixLatestControls(frame) && frame.sequence == n);
    // Two mixer ticks per IMU. Reading the same snapshot twice must not
    // integrate a second time or trigger a duplicate link publication.
    const auto revision = frame.revision;
    const auto heldPitch = pitchPidControlOutput.pidOutput;
    assert(mixLatestControls(frame) && frame.sequence == n && frame.revision == revision);
    assert(pitchPidControlOutput.pidOutput == heldPitch);
    assert(std::fabs(rollDampingControlOutput.dampingCommand + ControlParameters::k_Clp * .25f) < 1e-6f);
    if (!aircraftIsSingle()) {
      assert(std::fabs(equivalentRollControlOutput.equivalentRollRate - 3.25f / aircraftCount()) < 1e-6f);
      assert(configurationControlOutput.measuredRates[0] == 1.75f);
      assert(publishChildCommands(revision));
      assert(!publishChildCommands(frame.revision));
      pollFlightLinks(true, peers);
      pollFlightLinks(false, peers);
      assert(Serial3.tx.size() == n * 40 && Serial5.tx.size() == n * 40);
    }
  }
  if (aircraftIsSingle()) {
    assert(Serial3.tx.empty() && Serial5.tx.empty());
    assert(!processEquivalentRoll());
    return;
  }
  ang_vel_filtered[0] = .25f; // Restore the next live IMU input after the isolation check.
  const auto held = equivalentRollControlOutput;
  const auto beforeGap = configurationControlOutput.pidOutputs[1];
  for (unsigned n = 0; n < 50; ++n) {
    nowUs += 2000;
    assert(!publishControlSample(n, nowUs));
    peers.rollRate[1] = -1;
    assert(!publishPeerSamples(EquivalentRollGate::Right, peers));
    assert(!processEquivalentRoll());
    finishLocal(frame);
    assert(mixLatestControls(frame));
    assert(held.pidOutput == equivalentRollControlOutput.pidOutput);
    assert(configurationControlOutput.measuredRates[1] == .75f);
  }
  assert(publishPeerSamples(EquivalentRollGate::Left, peers));
  // Late wing feedback is visible at the next mixer tick, before another IMU.
  const auto beforeLate = frame;
  assert(processEquivalentRoll() && mixLatestControls(frame));
  assert(frame.sequence == beforeLate.sequence && frame.revision != beforeLate.revision);
  assert(configurationControlOutput.measuredRates[1] == -1.25f);
  assert(publishChildCommands(frame.revision));
  assert(mixLatestControls(frame) && !publishChildCommands(frame.revision));
  pollFlightLinks(false, peers);
  nowUs += 2000;
  assert(!publishControlSample(600, nowUs));
  finishLocal(frame);
  assert(mixLatestControls(frame));
  assert(configurationControlOutput.measuredRates[1] == -1.25f);
  assert(std::fabs(configurationControlOutput.pidOutputs[1] - beforeGap - 1.25f * .002f) < 1e-6f);
  // Finish the pending set, then deliver both wings before the next IMU.
  assert(publishPeerSamples(EquivalentRollGate::Left | EquivalentRollGate::Right, peers));
  assert(processEquivalentRoll());
  // Coalesce two local updates while one wake is pending.
  assert(!publishPeerSamples(EquivalentRollGate::Right | EquivalentRollGate::Left, peers));
  nowUs += 2000;
  assert(publishControlSample(601, nowUs));
  nowUs += 2000;
  assert(!publishControlSample(602, nowUs));
  finishLocal(frame);
  // Paired feedback is waiting for EqRoll, but the mixer can still run.
  assert(mixLatestControls(frame) && frame.readCycles == 602);
  const auto waiting = frame;
  assert(processEquivalentRoll() && !processEquivalentRoll());
  assert(mixLatestControls(frame) && frame.revision != waiting.revision);
  assert(frame.sequence == waiting.sequence);

  // A different flight mode invalidates prior outputs even before a new PID.
  ControlParameters::flight_mode = 0;
  nowUs += 2000;
  assert(!publishControlSample(603, nowUs));
  assert(mixLatestControls(frame) && currentFlightMode == MANUAL_MODE);
  assert(equivalentRollControlOutput.pidOutput == 0 && configurationControlOutput.pidOutputs[0] == 0);
  finishLocal(frame);
  assert(mixLatestControls(frame) && currentFlightMode == MANUAL_MODE);
  assert(linkFrameCounts().leftTx == 501 && linkFrameCounts().rightTx == 501);

  // Simulate the real 34-byte UART path and separate 1 ms RX service from
  // the 2 ms state collection. The last IMU is waiting for both wings.
  std::vector<uint8_t> left(34), right(34);
  left[0] = right[0] = 0x55;
  left[1] = right[1] = 0x71;
  left[2] = 1;
  left.back() = 0x55 + 0x71 + 1;
  right.back() = 0x55 + 0x71;
  append(Serial3, left);
  append(Serial5, left); // wrong side
  assert(!pollFlightLinks(false, peers));
  auto mask = pollFlightLinks(true, peers);
  assert(mask == EquivalentRollGate::Left && !publishPeerSamples(mask, peers));
  append(Serial5, right);
  mask = pollFlightLinks(true, peers);
  assert(mask == EquivalentRollGate::Right && publishPeerSamples(mask, peers));
  assert(processEquivalentRoll() && !pollFlightLinks(true, peers));
  assert(linkFrameCounts().leftRx == 1 && linkFrameCounts().rightRx == 1);

  // Mixer can reuse the airspeed output, but manual/idle must override it.
  ControlParameters::airspeed_control_enabled = 1;
  ControlParameters::flight_mode = 1;
  nowUs += 2000;
  assert(!publishControlSample(604, nowUs));
  assert(processAirspeed({nowUs, 15.f, true}));
  // Last airspeed sample is >100 ms old after the outage replay. The
  // existing PI rejects this interval and resumes with the next 20 ms one.
  assert(mixLatestControls(frame));
  finishLocal(frame);
  assert(mixLatestControls(frame) && !throttleControlOutput.speedControlActive);
  nowUs += 20000;
  assert(!publishControlSample(605, nowUs));
  assert(processAirspeed({nowUs, 14.f, true}));
  assert(mixLatestControls(frame));
  finishLocal(frame);
  assert(mixLatestControls(frame) && throttleControlOutput.speedControlActive);
  const auto heldThrottle = throttleControlOutput;
  assert(mixLatestControls(frame));
  nowUs += 2000;
  assert(!publishControlSample(605, nowUs));
  finishLocal(frame);
  assert(mixLatestControls(frame));
  assert(throttleControlOutput.integralTerm == heldThrottle.integralTerm);
  radio_channel3_normalized = -1;
  nowUs += 2000;
  assert(!publishControlSample(606, nowUs));
  assert(mixLatestControls(frame));
  finishLocal(frame);
  assert(mixLatestControls(frame) && !throttleControlOutput.speedControlActive);
  assert(throttleControlOutput.throttleCommand == 0.f);

  // Both roll algorithms must consume the same gated snapshot. A disabled
  // configuration PID must not cancel the segmented angle targets.
  ControlParameters::roll_controller = 1;
  ControlParameters::configurationAngle = 5.f;
  ControlParameters::configurationControlScale = 0;
  nowUs += 2000;
  assert(!publishControlSample(607, nowUs));
  assert(publishPeerSamples(EquivalentRollGate::Left | EquivalentRollGate::Right, peers));
  finishLocal(frame);
  assert(mixLatestControls(frame));
  assert(processEquivalentRoll() && !processEquivalentRoll() && mixLatestControls(frame));
  assert(segmentedRollControlOutput.selected && segmentedRollControlOutput.valid);
  assert(std::fabs(segmentedRollControlOutput.angleTarget[0] - .08726646f) < 1.e-6f);
  assert(std::fabs(segmentedRollControlOutput.angleTarget[1] + .08726646f) < 1.e-6f);
  assert(configurationControlOutput.pidOutputs[0] == 0 && equivalentRollControlOutput.pidOutput == 0);
  ControlParameters::roll_controller = 0;
  nowUs += 2000;
  assert(!publishControlSample(608, nowUs));
  assert(publishPeerSamples(EquivalentRollGate::Left | EquivalentRollGate::Right, peers));
  finishLocal(frame);
  assert(mixLatestControls(frame));
  assert(processEquivalentRoll() && mixLatestControls(frame));
  assert(!segmentedRollControlOutput.selected);
}

static void slave(bool left) {
  Stream &parent = left ? Serial5 : Serial3;
  Stream &child = left ? Serial3 : Serial5;
  Stream source;
  AircraftCommandLink sender;
  sender.configure(&source, nullptr);
  SlaveCommand cmd;
  cmd.mode = STABILIZE_MODE;
  cmd.target.pitch = .123f;
  assert(sender.setCommandLink(0, cmd));
  sender.sendPreparedChildCommands(1);
  assert(source.tx.size() == 40);
  AircraftPeerState peers;
  for (int n = 0; n < 500; ++n) {
    nowUs += n % 2 ? 1990 : 2010;
    publishLocalState({{.2f, 0, 0}, -.45f});
    pollFlightLinks(true, peers);
    pollFlightLinks(false, peers);
  }
  assert(parent.tx.size() == 500 * 34 && child.tx.empty());
  Stream statePort;
  AircraftSensorLink stateReceiver;
  stateReceiver.configure(nullptr, &statePort, left);
  std::vector<uint8_t> state(parent.tx.begin(), parent.tx.begin()+34);
  statePort.rx.insert(statePort.rx.end(), state.begin(), state.begin()+13);
  assert(!stateReceiver.receiveSensorData(peers, 0));
  statePort.rx.insert(statePort.rx.end(), state.begin()+13, state.end());
  assert(stateReceiver.receiveSensorData(peers, 0));
  assert(std::fabs(peers.rollRate[left ? 0 : 1] + .45f) < 1e-6f);
  assert(!stateReceiver.receiveSensorData(peers, 0));
  state[4] ^= 1;
  append(statePort, state);
  assert(!stateReceiver.receiveSensorData(peers, 0));
  state[4] ^= 1;
  stateReceiver.configure(nullptr, &statePort, !left);
  append(statePort, state);
  assert(!stateReceiver.receiveSensorData(peers, 0));

  child.freeBytes = 39;
  append(parent, source.tx);
  pollFlightLinks(false, peers);
  assert(child.tx.empty());
  child.freeBytes = 40;
  pollFlightLinks(false, peers);
  assert(child.tx == source.tx);
  pollFlightLinks(false, peers);
  assert(child.tx == source.tx);
  parent.rx.insert(parent.rx.end(), source.tx.begin(), source.tx.begin() + 10);
  pollFlightLinks(false, peers);
  assert(child.tx == source.tx);
  parent.rx.insert(parent.rx.end(), source.tx.begin() + 10, source.tx.end());
  parent.rx.back() ^= 1;
  pollFlightLinks(false, peers);
  assert(child.tx == source.tx);
  auto bad = source.tx;
  bad[4] ^= 1;
  append(parent, bad);
  bad = source.tx;
  bad[2] = 2;
  ++bad.back();
  append(parent, bad);
  pollFlightLinks(false, peers);
  assert(child.tx == source.tx);
  assert(std::fabs(latestParentCommand().target.pitch - .123f) < 1e-6f);
  // Two valid parent frames in one service pass cause two immediate relays.
  append(parent, source.tx);
  append(parent, source.tx);
  pollFlightLinks(false, peers);
  assert(child.tx.size() == 120 && linkFrameCounts().parentRx == 3);
  assert(linkFrameCounts().stateTx == 500);
  ControlParameters::pitch_controller = 1;
  assert(!publishControlSample(1, nowUs));
  ControlSample frame;
  assert(processPitch() && mixLatestControls(frame) && pitchIndiControlOutput.isValid);
  assert(processLocalRoll());
  assert(mixLatestControls(frame) && pitchIndiControlOutput.isValid);
  const auto sameImu = frame.sequence;
  cmd.masterContribution.throttle = .375f;
  source.tx.clear();
  assert(sender.setCommandLink(0, cmd));
  sender.sendPreparedChildCommands(2);
  append(parent, source.tx);
  pollFlightLinks(false, peers);
  assert(mixLatestControls(frame) && frame.sequence == sameImu);
  assert(std::fabs(commands.local.throttle - .375f) < .001f);
  assert(!processPitch() && !processLocalRoll() && !processEquivalentRoll());
}

// Runs last in its own replay process. Isolate the I terms without changing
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
    roll.prepare(false, false);
    const auto r = roll.updateMeasured(1.f, 0.f, -1.f, true, imu.dt, imu.dt);
    PitchPidControlOutput p{};
    pitch.prepare(false);
    pitch.updateAttitude(1.f, true, imu, p);
    pitch.updateRate(true, imu, p);
    near(r.rateTarget, angleI);
    near(p.rateTarget, angleI);
    near(r.pidOutput, rateI);
    near(p.pidOutput, rateI);
  };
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
    for (float gain : {1.f, 0.f, 1.f}) {
      Ki_FLAP_RATE = gain;
      controller.update(sample, {}, {}, false, false, false, out);
      for (int i = 0; i < 6; ++i)
        near(out.configuration.pidOutputs[i], gain * sample.intent.targets.configuration[i] * imu.dt);
    }
  }

  ThrottleController speed;
  airspeed_control_enabled = 1;
  airspeed_min = 8.f;
  airspeed_max = 22.f;
  throttle_cruise = .4f;
  Kp_airspeed = .1f;
  for (float gain : {.5f, 0.f, .5f}) {
    Ki_airspeed = gain;
    speed.update(.5f, 14.f, true, true, .02f);
    const auto out = speed.select(.5f, true, true);
    near(out.integralTerm, gain * .02f);
    near(out.throttleCommand, .5f + gain * .02f);
  }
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

int main(int argc, char **argv) {
  checkFlexibleServoDelay();
  assert(argc == 2);
  aircraftIdParameter = !std::strcmp(argv[1], "master") ? 1 : (!std::strcmp(argv[1], "left") ? 2 : 3);
  activateAircraftConfiguration();
  initializeCommandLinks();
  initializeSensorLinks();
  if (aircraftId() == 1) master(); else slave(aircraftIsLeft());
  // Quiescent reset must forget all gates, subscribers and cached outputs.
  resetControlPipeline();
  ControlSample frame;
  assert(!mixLatestControls(frame));
  const auto work = publishImuWork(0, 0);
  assert((work & ControlWork::Pitch) && (work & ControlWork::LocalRoll));
  assert(bool(work & ControlWork::Yaw) == (aircraftId() == 1));
  assert(!(work & ControlWork::EquivalentRoll));
  assert(processPitch() && processLocalRoll() && !processEquivalentRoll());
  if (work & ControlWork::Yaw) assert(processYaw());
  assert(mixLatestControls(frame) && frame.sequence == 1);
  assert(mixLatestControls(frame));
  if (aircraftId() == 1) checkIndividualIntegrals();
  assert(!criticalDepth);
  std::printf("OK count=%d role=%s\n", aircraftCount(), argv[1]);
}
