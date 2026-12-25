#pragma once
#include "control/control_sample.h"
#include "control/error_integral.h"
#include "control/roll_common/roll_feedback.h"
#include "control/roll_common/roll_pid.h"

struct AircraftPeerState;

// 等效滚转与构型使用同一组测量。分段模式仅替代滚转通道，构型仍可独立启用。
class EquivalentRollController {
public:
  void updateAttitude(const ControlSample &input, const AircraftPeerState &peers,
                      const RollFeedback &feedback, bool restartRoll, EquivalentRollResult &out);
  void updateRate(const ImuFeedback &imu, bool restartConfiguration, EquivalentRollResult &out);
  static void measureRoll(const RollFeedback &feedback, bool equivalent, EquivalentRollControlOutput &out);
  static void measureConfiguration(const ImuFeedback &imu, const AircraftPeerState &peers,
                                   ConfigurationControlOutput &out);

private:
  RollPid pid;
  bool configurationActive = false;
  ErrorIntegral configurationIntegral[6];
};
