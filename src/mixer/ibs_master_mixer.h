#pragma once
#include "control/control_sample.h"
#include "mixer/aileron_actuator_model.h"
#include "mixer/common_master_mixer.h"

struct IbsAllocationSettings {
  float common = 0.20f, opposing = 0.10f;
  bool suppressLocalDamping = true;
};
#if defined(COFLY_BUILD_SIL) && COFLY_BUILD_SIL
inline IbsAllocationSettings ibsAllocationSettings{}; // Set once before starting a local SIL node.
#else
constexpr IbsAllocationSettings ibsAllocationSettings{};
#endif

class IbsAllocator {
public:
  void update(const ControlSample &sample, RollIbsControlOutput &out);
private:
  AileronActuatorModel servo;
  float position[3]{}, previous[3]{};
};

RollAllocation mixIbsRoll(const RollIbsControlOutput &out);
