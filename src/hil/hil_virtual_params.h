#pragma once
#include "hil/hil_protocol.h"
struct FlightParameter;
namespace Hil {
bool editableInSession(const FlightParameter &parameter);
void beginRamTuning();
uint16_t receiveParameters(const Decoded& chunk);
uint16_t tuneParameter(const Decoded&);
bool parametersPending();
bool parametersActive();
void restoreParameters();
}
