#pragma once
#include "control/control_sample.h"

struct AirspeedSample;

// 只有这个接口接触跨线程快照。一次计算使用同一批 IMU、本机指令和左右机数据。
namespace ControlSnapshots {
struct Inputs {
  ControlSample sample;
  uint8_t sides = 0;
  bool rollReady() const;
};

struct Outputs {
  ControlSample sample;
  PitchResult pitch;
  YawRateControlOutput yaw;
  RollDampingControlOutput damping;
  EquivalentRollResult roll;
};

struct ThrottleInput {
  float target;
  bool automatic;
  uint32_t epoch;
};

void reset();
bool take(uint32_t mode, Inputs &input);
bool publish(Outputs &output);
void publishAirspeed(const AirspeedSample &sample);
AirspeedSample latestAirspeed(); // 只读诊断，不消费给控制器的通知
bool takeAirspeed(AirspeedSample &sample);
ThrottleInput readThrottle();
bool publishThrottle(uint32_t epoch, const ThrottleControlOutput &result);
bool readForMixer(ControlSample &input, const uint32_t *lastRevision);
} // namespace ControlSnapshots
