#pragma once
#include "control/control_sample.h"

struct AirspeedSample;
struct AircraftPeerState;
void runYawController(const ControlSample &input, bool changed, YawRateControlOutput &out);
void runEquivalentRollController(const ControlSample &input, const AircraftPeerState &peers,
                            bool changed, EquivalentRollResult &out);
ThrottleControlOutput runAirspeedController(const ControlSample &input, const AirspeedSample &sample, float sampleDt);
