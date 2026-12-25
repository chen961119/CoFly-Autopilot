// Logical step time drives control and link timestamps. Transport deadlines use wall time.
#pragma once
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
namespace Hil {
void setStepTime(uint32_t step);
void setMixerOffset(uint32_t offsetUs);
uint64_t simulationUs();
uint32_t communicationUs(); uint32_t communicationMs();
}
inline uint32_t interaircraftClockUs(){return Hil::communicationUs();}
inline uint32_t interaircraftClockMs(){return Hil::communicationMs();}
#else
#include <Arduino.h>
inline uint32_t interaircraftClockUs(){return micros();}
inline uint32_t interaircraftClockMs(){return millis();}
#endif
