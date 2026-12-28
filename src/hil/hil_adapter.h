// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：唯一模型状态发布边界：本机 att=deg→rad、机体系 ang_vel=deg/s→rad/s；同时发布空速值/有效性/逻辑采样时间，再调用共用速度滤波和角加速度差分。只给 A 发布八通道遥控；绝不替 PC 填 B/C 目标或上级贡献。四元数为 WXYZ，反演原公开姿态 roll/yaw 符号。
// CoFly HIL NEW | 2026-10-21 v1.0
#pragma once
#include "hil/hil_protocol.h"
bool hilApplyLocalState(const Hil::State&,uint32_t step,bool first);
bool hilApplyRadioInput(const Hil::State &state);
