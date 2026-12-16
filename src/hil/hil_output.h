// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：调用唯一 runControlCycle→新基线 PWM 映射→共享最终锁定/限幅→原命令打包。结果 5 路顺序为副翼1/副翼2/升降/油门/方向，单位整数 us。新基线 trim 已为绝对 us，不再加1500；虚拟许可只决定回传量，不触碰实物 Servo。
// CoFly HIL NEW | 2026-10-21 v1.0
#pragma once
#include <stdint.h>
void hilSetVirtualOutputPermit(bool);
bool hilVirtualOutputLocked();
bool hilRunSharedControl(uint16_t pwm[5]);
bool hilPwmContract(uint16_t minimum[5],uint16_t maximum[5],uint16_t locked[5]);
