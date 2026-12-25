#include "math/math_utils.h"
#include <Arduino.h>

using namespace Eigen;

// 返回正数 x 的平方根倒数，供向量和四元数归一化使用。
float invSqrt(float x) {
  // 姿态解算中的归一化运算；当前直接求平方根倒数。
  return 1.0 / sqrtf(x);
}

// 将滚转、俯仰、偏航欧拉角转换为 Eigen 四元数；输入角单位为弧度。
Quaternionf eulerToQuaternion(float phi, float theta, float psi) {
  Quaternionf q;

  // 计算半角
  float cy = cosf(psi * 0.5f);
  float sy = sinf(psi * 0.5f);
  float cp = cosf(theta * 0.5f);
  float sp = sinf(theta * 0.5f);
  float cr = cosf(phi * 0.5f);
  float sr = sinf(phi * 0.5f);

  // 计算四元数分量
  q.w() = cr * cp * cy + sr * sp * sy;
  q.x() = sr * cp * cy - cr * sp * sy;
  q.y() = cr * sp * cy + sr * cp * sy;
  q.z() = cr * cp * sy - sr * sp * cy;

  return q;
}

// 将负指令截为零；非负指令保持原值。
float keeppositive(float command) {
  if (command > 0.0)
    return command;
  else
    return 0.0;
}
