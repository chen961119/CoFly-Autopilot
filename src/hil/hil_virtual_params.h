#pragma once
#include "hil/hil_protocol.h"
namespace Hil {
uint16_t receiveParameters(const Decoded& chunk);
bool parametersPending();
bool parametersActive();
void restoreParameters();
}
