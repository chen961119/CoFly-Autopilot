#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_runtime.h"
#include "hil/hil_adapter.h"
#include "hil/hil_clock.h"
#include "hil/hil_output.h"
#include "hil/hil_can_phase.h"
#include "config/aircraft_config.h"
#include "tasks/flight_tasks.h"
#include "control/control_pipeline.h"
#include "control/control_snapshots.h"
#include "links/interaircraft_comm.h"
#include "sensors/sensor_processing.h"
#include "imu/filters.h"
#include "parameters/control_parameters.h"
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
AirspeedSchedule airSchedule;
AirspeedFilter airFilter;
AirspeedSample air;
static_assert(HilConfig::StepUs <= AirspeedSamplePeriodUs, "Simulation must resolve airspeed acquisition");
static_assert(AirspeedPublishPeriodUs % HilConfig::StepUs == 0, "Airspeed must publish on a simulation step");

bool serviceLinks(uint8_t operation) {
  AircraftPeerState peers;
  const uint8_t sides = serviceFlightLinks(operation, peers);
  if (sides) publishPeerSamples(sides, peers);
  return linkFault() == LinkFault::None;
}
} // namespace

bool prepareImu(const State &state, uint32_t step) {
  pending = state;
  indexInSession = step;
  ready = 0;
  if (!dispatch(Job::Prepare)) return false;
  if (aircraftId()!=1) return true;
  if (!(state.flags & StateRadioFrame)) return step!=0;
  return dispatch(Job::Radio) && dispatch(Job::FlightModeManager);
}

bool execute(Job job) {
  switch (job) {
  case Job::Prepare: {
    if (!hilApplyLocalState(pending, indexInSession, indexInSession == 0)) return false;
    publishLocalImuState();
    if (indexInSession == 0) {
      airSchedule = {};
      airFilter = {};
    }
    // 2 ms 步长在第一个到达采样时刻的仿真步取值，间隔交替为 6/4 ms。
    const auto action = airSchedule.poll(uint32_t(simulationUs()));
    if (action != AirspeedSchedule::Action::Wait) {
      airspeed = pending.airspeed; // 日志保留未滤波值。
      if (aircraftId() == 1) {
        const auto now = interaircraftClockUs();
        airFilter.update({now, airspeed, true}, now, ControlParameters::airspeed_lpf_hz);
        if (action == AirspeedSchedule::Action::Publish) {
          air = airFilter.publish();
          ready |= ControlWork::Airspeed;
        }
      }
    }
    return true;
  }
  case Job::Radio:
    return hilApplyRadioInput(pending);
  case Job::FlightModeManager:
    updateFlightModeManager(true);
    return true;
  case Job::ReceiveState:   return serviceLinks(LinkWork::ReceiveState);
  case Job::ReceiveCommand: return serviceLinks(LinkWork::ReceiveCommand);
  case Job::SendState:      return serviceLinks(LinkWork::SendState);
  case Job::SendCommand:    return serviceLinks(LinkWork::SendCommand);
  case Job::Publish:
    // The board IMUSensor task releases controllers using the same event mask as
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
  // The step barrier releases Mixer only after the active mode completed.
  if (!dispatch(Job::Mix)) return false;
  std::memcpy(pwm, virtualPwm, sizeof(virtualPwm));
  return true;
}

#if defined(COFLY_BUILD_SIL)
bool dispatch(Job job) { return execute(job); }

bool dispatchControllers(uint32_t work, const AirspeedSample *sample) {
  // Match the HIL RTOS dispatcher: latch the published sample for the next IMU snapshot.
  if (sample) ControlSnapshots::publishAirspeed(*sample);
  if ((work & ControlWork::Stabilize) && !FlightTasks::control(ControlWork::Stabilize)) return false;
  if ((work & ControlWork::Manual) && !FlightTasks::control(ControlWork::Manual)) return false;
  return !sample || FlightTasks::airspeed(*sample);
}
#endif
} // namespace Hil
#endif
