#pragma once
#include "control/control_sample.h"
#include "control/error_integral.h"
#include "control/roll_common/roll_feedback.h"
#include "control/roll_common/roll_pid.h"

struct AircraftPeerState;

// 等效滚转与构型使用同一组测量。分段模式仅替代滚转通道，构型仍可独立启用。
class EquivalentRollController {
public:
  void update(const ControlSample &input, const AircraftPeerState &peers,
              const RollFeedback &feedback, bool changed, bool segmented,
              bool rollChanged, EquivalentRollResult &out);
  static void measureConfiguration(const ImuFeedback &imu, const AircraftPeerState &peers,
                                   ConfigurationControlOutput &out);

private:
  RollPid pid;
  void updateRoll(float target, bool enabled, const RollFeedback &feedback,
                  const ImuFeedback &imu, EquivalentRollControlOutput &out);
  void updateConfiguration(const float (&targets)[6], bool enabled, const ImuFeedback &imu,
                           const AircraftPeerState &peers, ConfigurationControlOutput &out);
  ErrorIntegral configurationIntegral[6];
};
