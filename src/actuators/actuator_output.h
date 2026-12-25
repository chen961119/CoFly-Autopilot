#pragma once
#include "control/control_types.h"

// 最终写给舵机的物理 PWM，单位 μs：副翼1/副翼2/升降舵/油门/方向舵。
extern float ActuatorOutput[5];

bool attachActuators();
void commandSafeActuatorPositions();
struct ControlSample;
// Mixer 共用入口，锁存链路和控制结果，再将五路逻辑指令映射为 PWM。
bool mixAndMapControls(ControlSample &input, bool enabled);
void applyActuatorCommands();

void finalizeActuatorPwm(bool locked);
