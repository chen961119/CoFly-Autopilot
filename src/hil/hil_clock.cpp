// Logical step time drives control and link timestamps. Transport deadlines use wall time.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_clock.h"
#include "system/flight_clock.h"
namespace Hil {
namespace {uint64_t simulated=0;}
void setStepTime(uint32_t step){simulated=uint64_t(step)*HilConfig::StepUs;current_time=uint32_t(simulated);dt=float(HilConfig::StepUs)*1.0e-6f;}
// The transport and sensor clock stays at the step boundary. Only the
// actuator-side clock advances inside the held 2 ms plant interval.
void setMixerOffset(uint32_t offsetUs) {
  current_time = uint32_t(simulated + offsetUs);
  dt = float(MixerPeriodUs) * 1.0e-6f;
}
uint64_t simulationUs(){return simulated;}
uint32_t communicationUs(){return uint32_t(simulated+HilConfig::EpochUs);}
uint32_t communicationMs(){return uint32_t((simulated+HilConfig::EpochUs)/1000u);}
}
#endif
