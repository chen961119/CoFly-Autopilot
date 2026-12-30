#pragma once
#include "control/equivalent_roll/equivalent_roll_controller.h"
#include "control/segmented_roll/segmented_roll_controller.h"
#include "control/roll_ibs/roll_ibs_controller.h"
#include "control/pitch_pid/pitch_pid_controller.h"
#include "control/yaw_rate_pid/yaw_rate_pid_controller.h"
#include "control/pitch_indi/pitch_indi_controller.h"
#include "control/roll_damping/roll_damping_controller.h"
#include "airspeed/throttle_controller.h"
// 每块飞控一套本机控制器；主/从角色入口复用这些对象。
struct ControllerInstances {
  EquivalentRollController equivalentRoll;
  SegmentedRollController segmentedRoll;
  RollIbsController rollIbs;
  PitchPidController pitchPid;
  YawRatePidController yawRate;
  PitchIndiController pitchIndi;
  ThrottleController throttle;
  RollDampingController rollDamping;
};
ControllerInstances &controlControllers();
