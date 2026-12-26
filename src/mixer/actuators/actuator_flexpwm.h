#pragma once

namespace ActuatorFlexPwm {
// 五路顺序与 ActuatorOutput 一致。只有全部计数器已装载配平后才接通引脚。
bool begin(const float (&trimUs)[5]);
void write(const float (&pulseUs)[5]);
}
