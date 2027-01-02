#pragma once
#include "hil/hil_protocol.h"
#include "config/aircraft_config.h"
struct FlightParameter;
namespace Hil {
bool editableInSession(const FlightParameter &parameter);
void beginRamTuning();
uint16_t receiveParameters(const Decoded& chunk);
uint16_t tuneParameter(const Decoded&);
#if defined(COFLY_BUILD_SIL) && COFLY_AIRCRAFT_COUNT == 3
bool applySilPeerValue(size_t index,double value);
uint16_t silSelect(const char *command);
void silFinishTune(const FlightParameter &parameter,bool changed);
#endif
bool parametersPending();
bool parametersActive();
void restoreParameters();
}
