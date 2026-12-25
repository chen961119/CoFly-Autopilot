#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_runtime.h"
#include "hil/hil_adapter.h"
#include "hil/hil_clock.h"
#include "hil/hil_output.h"
#include "hil/hil_serial_hooks.h"
#include "config/aircraft_config.h"
#include "control/control_pipeline.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "sensors/sensor_processing.h"
#include "sensors/filters.h"
#include "system/flight_clock.h"
#include <cstring>

namespace Hil {
namespace {
// Single owner between dispatches. PREPARE is accepted once per step by
// Session. RUN waits for upstream commands before latching the local intent.
State pending;
uint32_t indexInSession;
uint32_t ready;
uint16_t virtualPwm[5];
AirspeedSample air;
static_assert(AirspeedPeriodUs % HilConfig::StepUs == 0, "Airspeed must fall on a simulation step");

bool serviceLinks(uint8_t operation) {
  AircraftPeerState peers;
  const uint8_t sides = serviceFlightLinks(operation, peers);
  if (sides && publishPeerSamples(sides, peers)) ready |= ControlWork::EquivalentRoll;
  return serialLastFault() == SerialFault::None;
}
} // namespace

bool prepareImu(const State &state, uint32_t step) {
  pending = state;
  indexInSession = step;
  ready = 0;
  return dispatch(Job::Prepare);
}

bool execute(Job job) {
  switch (job) {
  case Job::Prepare:
    if (!hilApplyLocalState(pending, indexInSession, indexInSession == 0)) return false;
    publishLocalImuState();
    if (indexInSession % (AirspeedPeriodUs / HilConfig::StepUs) == 0) {
      publishHilAirspeed(pending.airspeed);
      air = {static_cast<uint32_t>(simulationUs()), airspeed, airspeedValid()};
      if (aircraftId() == 1) ready |= ControlWork::Airspeed;
    }
    return true;
  case Job::ReceiveState:   return serviceLinks(LinkWork::ReceiveState);
  case Job::ReceiveCommand: return serviceLinks(LinkWork::ReceiveCommand);
  case Job::SendState:      return serviceLinks(LinkWork::SendState);
  case Job::SendCommand:    return serviceLinks(LinkWork::SendCommand);
  case Job::Publish:
    // The board IMU task releases controllers using the same event mask as
    // live flight. Only the simulator waits for this step's consumers.
    ready |= publishImuWork(0, static_cast<uint32_t>(simulationUs()));
    return dispatchControllers(ready, (ready & ControlWork::Airspeed) ? &air : nullptr);
  case Job::Mix:
    return hilMixVirtualOutput(virtualPwm);
  }
  return false;
}

bool runStep(uint16_t pwm[5]) {
  if (!dispatch(Job::Publish)) return false;
  // One plant observation and one response per RUN. Between observations
  // the mixer samples held results without advancing any feedback controller.
  static_assert(HilConfig::StepUs % MixerPeriodUs == 0, "Integral mixer ticks per plant step");
  for (uint32_t offset = 0; offset < HilConfig::StepUs; offset += MixerPeriodUs) {
    setMixerOffset(offset);
    if (!dispatch(Job::Mix)) return false;
  }
  std::memcpy(pwm, virtualPwm, sizeof(virtualPwm));
  return true;
}

#if defined(COFLY_BUILD_SIL)
bool dispatch(Job job) { return execute(job); }

bool dispatchControllers(uint32_t work, const AirspeedSample *sample) {
  if ((work & ControlWork::Pitch) && !processPitch()) return false;
  if ((work & ControlWork::Yaw) && !processYaw()) return false;
  if ((work & ControlWork::LocalRoll) && !processLocalRoll()) return false;
  if ((work & ControlWork::EquivalentRoll) && !processEquivalentRoll()) return false;
  return !sample || processAirspeed(*sample);
}
#endif
} // namespace Hil
#endif
