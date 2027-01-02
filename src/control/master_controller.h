#pragma once
#include "control/control_sample.h"

struct AircraftPeerState;
void runYawController(const ControlSample &input, bool restart, YawRateControlOutput &out);
void runRollAttitude(const ControlSample &input, const AircraftPeerState &peers,
                     bool restart, RollResult &out);
void runRollRate(const ControlSample &input, RollResult &out);
