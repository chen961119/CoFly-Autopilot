#include "math/units.h"
#include "control/control_output.h"
#include "mixer/command_generation.h"
#include "mixer/mix_controls.h"
#include "mixer/ibs_master_mixer.h"
#include "flight_mode_manager/control_modes.h"
#include "config/aircraft_config.h"
#include "parameters/control_parameters.h"
#include <cmath>

ControlTargets targets{};
SlaveControlTargets slaveTargets[CONTROL_AIRCRAFT_SLOTS]{};
SlaveCommand slaveCommands[CONTROL_AIRCRAFT_SLOTS]{};

// 根据本周期运动目标和原始分配结果生成从机目标、作动器贡献和待发送命令。
void generateSlaveCommand() {
  for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
    slaveTargets[i].pitch = i < static_cast<unsigned>(aircraftCount() - 1) ? targets.pitch : 0;
    slaveCommands[i] = {};
  }

  // 5/7 机旧策略用滚转杆改变各机俯仰。仅在主动选用分段滚转时，
  // 去掉这项额外的滚转输入，保留各机已收到的 targets.pitch。
  const float roll = segmentedRollControlOutput.selected ? 0.0f : targets.roll;
  const float rollCommand = equivalentRollControlOutput.pidOutput;
  const bool strategy1 = mixerStrategyCommand > 0.2f;
  const bool strategy2 = mixerStrategyCommand < 0.2f && mixerStrategyCommand > -0.2f;
  if (aircraftCount() == 3) {
    if (strategy1) {
      // slaveTargets[0].pitch = targets.pitch;
      // slaveTargets[1].pitch =  targets.pitch;
    } else if (strategy2) {
      slaveTargets[0].pitch += Units::toRadians(10.0f) * equivalentRollControlOutput.filteredPidOutput;
      slaveTargets[1].pitch += -Units::toRadians(10.0f) * equivalentRollControlOutput.filteredPidOutput;
    } else {
      const float coeab = fabsf(configurationControlOutput.angleErrors[0]) > Units::toRadians(20.0f)
          ? fabsf(configurationControlOutput.angleErrors[0]) / Units::toRadians(20.0f) : 0.8f;
      const float coeac = 1.0f;
      const float coeroll = 0.2f;
      const float ab = configurationControlOutput.pidOutputs[0], ac = configurationControlOutput.pidOutputs[1];
      // 与原 mixer 的两路原始副翼公式一致，不从缩放/刹车后的输出反推。
      const float b1 = 1.016 * coeroll * rollCommand + coeab * 0.864 * ab - coeac * 0.62 * ac;
      const float b2 = 0.593 * coeroll * rollCommand - coeab * 0.27 * ab - coeac * 0.08 * ac;
      const float c1 = -0.593 * coeroll * rollCommand + coeab * 0.08 * ab + coeac * 0.27 * ac;
      const float c2 = -1.016 * coeroll * rollCommand + coeab * 0.62 * ab - coeac * 0.864 * ac;
      slaveTargets[0].pitch += Units::toRadians(15.0f) * equivalentRollControlOutput.filteredPidOutput + Units::toRadians(3.0f) * (b1 + b2);
      slaveTargets[1].pitch += -Units::toRadians(15.0f) * equivalentRollControlOutput.filteredPidOutput + Units::toRadians(3.0f) * (c1 + c2);
    }
  } else if (aircraftCount() == 5) {
    // slaveTargets[2].pitch += 0.3 * 1.2 * roll;
    // slaveTargets[0].pitch += 0.15 * 1.2 * roll;
    // slaveTargets[1].pitch += -0.15 * 1.2 * roll;
    // slaveTargets[3].pitch += -0.3 * 1.2 * roll;
  } else if (aircraftCount() == 7) {
    // slaveTargets[4].pitch += 0.5 * 1.8 * roll;
    // slaveTargets[2].pitch += 0.3 * 1.8 * roll;
    // slaveTargets[0].pitch += 0.15 * 1.8 * roll;
    // slaveTargets[1].pitch += -0.15 * 1.8 * roll;
    // slaveTargets[3].pitch += -0.3 * 1.8 * roll;
    // slaveTargets[5].pitch += -0.5 * 1.8 * roll;
  }

  const float brakeOffset = ::brakeEnabled ? ControlParameters::brake_aileron_offset : 0.0f;
  for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
    ActuatorCommand &child = commands.slaves[i];
    if (currentFlightMode == MANUAL_MODE) {
      // child.elevator = commands.local.elevator -
      //     0.5f * (child.aileron1 + child.aileron2) / 2;
      child.elevator = commands.local.elevator;
    }
    child.aileron1 = child.aileron1 + brakeOffset;
    child.aileron2 = child.aileron2 + brakeOffset;
  }
  for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
    slaveCommands[i].mode = currentFlightMode;
    slaveCommands[i].pitchController = activePitchController;
    slaveCommands[i].target = slaveTargets[i];
    slaveCommands[i].masterContribution = commands.slaves[i];
    slaveCommands[i].suppressRollDamping = aircraftCount() == 3 && currentFlightMode == STABILIZE_MODE &&
        rollIbsControlOutput.selected && ibsAllocationSettings.suppressLocalDamping;
  }
}
