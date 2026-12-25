#pragma once
#include "hil/hil_protocol.h"
struct AirspeedSample;

namespace Hil {
// The session has one outstanding job at a time. The board dispatches to
// the actual workers. SIL calls the same entry points on its current thread.
enum class Job : uint8_t { Prepare, Publish, ReceiveState, ReceiveCommand, SendState, SendCommand, Mix, Radio, FlightModeManager };
bool dispatch(Job job);
bool dispatchControllers(uint32_t work, const AirspeedSample *air);
bool execute(Job job);
bool prepareImu(const State &state, uint32_t step);
bool runStep(uint16_t pwm[5]);
}
