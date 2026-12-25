#pragma once

#include <ArduinoEigenDense.h>

float invSqrt(float x);
float keeppositive(float command);
// phi/theta/psi 分别为绕 X/Y/Z 轴的滚转/俯仰/偏航角，单位为弧度。
// 返回四元数，不修改共享姿态状态。
Eigen::Quaternionf eulerToQuaternion(float phi, float theta, float psi);
