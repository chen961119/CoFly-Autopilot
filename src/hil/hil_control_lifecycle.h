// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：新会话复位边界：重建新版本 ControllerInstances（含空速 PI/INDI/偏航历史）、输出、目标、模式、手动输入、滤波器、差分历史、本机/远端状态。链路对象/解析器由 serial_phase 复位。保留参数，作动器不写出；PREPARE 在 RUN 前重新发布传感器。
// CoFly HIL NEW | 2026-10-21 v1.0
#pragma once
void hilResetSharedControl();
