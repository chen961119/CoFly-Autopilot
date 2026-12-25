#pragma once
#include "control/control_sample.h"

struct AircraftPeerState;
void runYawController(const ControlSample &input, bool restart, YawRateControlOutput &out);
void runRollAttitude(const ControlSample &input, const AircraftPeerState &peers,
                     bool restart, EquivalentRollResult &out);
void runRollRate(const ImuFeedback &imu, bool restartConfiguration, EquivalentRollResult &out);
