#pragma once
#include "control/control_sample.h"
#include "control/error_integral.h"
#include "control/roll_common/roll_feedback.h"
#include "control/roll_common/roll_pid.h"

struct AircraftPeerState;

// 整机滚转和相对构型均属于等效 PID。其他算法只复用静态测量函数。
class EquivalentRollController {
public:
  void updateAttitude(const ControlSample &input, const AircraftPeerState &peers,
                      const RollFeedback &feedback, bool restartRoll, EquivalentRollResult &out);
  void updateRate(const ImuFeedback &imu, EquivalentRollResult &out);
  static void measureRoll(const RollFeedback &feedback, bool equivalent, EquivalentRollControlOutput &out);
  static void measureConfiguration(const ImuFeedback &imu, const AircraftPeerState &peers,
                                   ConfigurationControlOutput &out);

private:
  RollPid pid;
  bool configurationActive = false;
  ErrorIntegral configurationIntegral[6];
};
