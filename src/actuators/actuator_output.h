#pragma once
#include <stdint.h>
#include "control/control_types.h"

// 最终写给舵机的物理 PWM，单位 μs：副翼1/副翼2/升降舵/油门/方向舵。
extern float ActuatorOutput[5];

bool attachActuators();
void commandSafeActuatorPositions();
struct ControlSample;
// Mixer 共用入口，使用同一份控制结果及其输入，将五路逻辑指令映射为 PWM。
bool mixAndMapControls(ControlSample &input, bool enabled, const uint32_t *lastRevision = nullptr);
void applyActuatorCommands();

void finalizeActuatorPwm(bool locked);
