#include "math/units.h"
#include "sensors/filters.h"
#include "sensors/sensor_processing.h"
#include "sensors/imu_internal.h"
#include "math/math_utils.h"
#include "math/math_constants.h"
#include "system/flight_clock.h"

namespace {
PX4LowPassFilter2p gyroLowpass[3];
}

// 按采样频率和截止频率（Hz）计算二阶低通系数；非正参数时改为直接透传。
void PX4LowPassFilter2p::set_cutoff_frequency(float sample_freq, float cutoff_freq) {
  clear();
  if (sample_freq <= 0.0f || cutoff_freq <= 0.0f) {
    _b0 = 1.0f; _b1 = 0.0f; _b2 = 0.0f;
    _a1 = 0.0f; _a2 = 0.0f;
    return;
  }
  const float fr = sample_freq / cutoff_freq;
  const float ohm = tanf(PI / fr);
  const float c = 1.0f + 2.0f * cosf(PI / 4.0f) * ohm + ohm * ohm;
  _b0 = ohm * ohm / c;
  _b1 = 2.0f * _b0;
  _b2 = _b0;
  _a1 = 2.0f * (ohm * ohm - 1.0f) / c;
  _a2 = (1.0f - 2.0f * cosf(PI / 4.0f) * ohm + ohm * ohm) / c;
}

// 输入一个新样本，更新二阶滤波器内部状态并返回滤波结果。
float PX4LowPassFilter2p::apply(float sample) {
  if (_b1 == 0.0f) return sample; // 未配置或禁用低通时精确透传。
  if (!initialized) {
    // 以首个样本为直流基准。恒定输入的内部状态精确为零，
    // 避免稳态舍入误差被下一步角加速度差分放大。
    initialSample = sample;
    _delay_element_1 = _delay_element_2 = 0.0f;
    initialized = true;
    return sample;
  }
  float delay_element_0 = (sample - initialSample) - _delay_element_1 * _a1 - _delay_element_2 * _a2;
  float output = delay_element_0 * _b0 + _delay_element_1 * _b1 + _delay_element_2 * _b2;
  _delay_element_2 = _delay_element_1;
  _delay_element_1 = delay_element_0;
  return initialSample + output;
}

// 各机在本地采样频率下生成所有控制器共用的角速度反馈。
void initializeControlFilters(float hz) {
  constexpr float feedbackCutoffHz = 40.0f;
  for (auto &lowpass : gyroLowpass)
    lowpass.set_cutoff_frequency(hz, feedbackCutoffHz);
  initializeAngularAccelerationFilters(hz);
}

// 每个陀螺仪样本推进一次，控制器仅读取结果，不重复推进滤波状态。
void updateAngularVelocityFilters() {
  for (unsigned int axis = 0; axis < 3; ++axis)
    ang_vel_filtered[axis] = gyroLowpass[axis].apply(ang_vel[axis]);
}

float B_madgwick_adaptive = 0.04; // 动态权重
float base_B_madgwick = 0.04;     // 基准权重

float att[3] = {};

float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f}; // W/X/Y/Z，初始机体水平。

// 用当前 IMU 的六轴测量值更新姿态。
void Madgwick() {
  Madgwick6DOF(Units::toDegrees(imuGyro[0]), Units::toDegrees(imuGyro[1]), Units::toDegrees(imuGyro[2]),
               Units::gravityUnits(imuAccel[0]), Units::gravityUnits(imuAccel[1]),
               Units::gravityUnits(imuAccel[2]), dt);
}

// 六轴姿态融合，加速度计修正姿态，陀螺仪积分预测姿态。
void Madgwick6DOF(float gx, float gy, float gz, float ax, float ay, float az,
                  float invSampleFreq) {
  // 六轴姿态融合：无磁力计时只用角速度与重力方向修正姿态。
  // 加速度模长偏离 1 g 越多，越降低加速度反馈权重。
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;
  float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2, _8q1, _8q2, q0q0, q1q1, q2q2,
      q3q3;

  // 陀螺仪由 deg/s 换算为 rad/s。
  gx *= 0.0174533f;
  gy *= 0.0174533f;
  gz *= 0.0174533f;

  // 根据角速度计算四元数变化率。
  qDot1 = 0.5f * (-quat[1] * gx - quat[2] * gy - quat[3] * gz);
  qDot2 = 0.5f * (quat[0] * gx + quat[2] * gz - quat[3] * gy);
  qDot3 = 0.5f * (quat[0] * gy - quat[1] * gz + quat[3] * gx);
  qDot4 = 0.5f * (quat[0] * gz + quat[1] * gy - quat[2] * gx);

  // 加速度计全零时不计算反馈，避免除以零。
  if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
    // 1. 计算加速度向量的模
    float acc_norm = sqrt(ax * ax + ay * ay + az * az);

    // 2. 计算与 1.0g 的偏离值
    float acc_error = abs(acc_norm - 1.0f);

    // 3. 动态调整权重：如果偏离超过 0.1g，开始线性减小权重
    // 当偏离达到 0.5g 时，权重降至极低，几乎完全信任陀螺仪积分
    if (acc_error < 0.1f) {
      B_madgwick_adaptive = base_B_madgwick;
    } else {
      // 线性插值：偏离 0.1g~0.5g 之间，权重从 0.04 降到 0.001
      B_madgwick_adaptive =
          base_B_madgwick *
          (1.0f - constrain((acc_error - 0.1f) / 0.4f, 0.0f, 0.98f));
    }
    recipNorm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    // 缓存重复使用的四元数乘积。
    _2q0 = 2.0f * quat[0];
    _2q1 = 2.0f * quat[1];
    _2q2 = 2.0f * quat[2];
    _2q3 = 2.0f * quat[3];
    _4q0 = 4.0f * quat[0];
    _4q1 = 4.0f * quat[1];
    _4q2 = 4.0f * quat[2];
    _8q1 = 8.0f * quat[1];
    _8q2 = 8.0f * quat[2];
    q0q0 = quat[0] * quat[0];
    q1q1 = quat[1] * quat[1];
    q2q2 = quat[2] * quat[2];
    q3q3 = quat[3] * quat[3];

    // 梯度下降得到重力方向误差。
    s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * quat[1] - _2q0 * ay - _4q1 +
         _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    s2 = 4.0f * q0q0 * quat[2] + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 +
         _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    s3 = 4.0f * q1q1 * quat[3] - _2q1 * ax + 4.0f * q2q2 * quat[3] - _2q2 * ay;
    // 仅四个分量全为零时跳过修正。先按最大绝对值缩放，避免小梯度平方下溢。
    const float scale = fmaxf(fmaxf(fabsf(s0), fabsf(s1)), fmaxf(fabsf(s2), fabsf(s3)));
    if (scale != 0.0f) {
      s0 /= scale;
      s1 /= scale;
      s2 /= scale;
      s3 /= scale;
      recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
      qDot1 -= B_madgwick_adaptive * (s0 * recipNorm);
      qDot2 -= B_madgwick_adaptive * (s1 * recipNorm);
      qDot3 -= B_madgwick_adaptive * (s2 * recipNorm);
      qDot4 -= B_madgwick_adaptive * (s3 * recipNorm);
    }
  }

  // 积分并归一化四元数。
  quat[0] += qDot1 * invSampleFreq;
  quat[1] += qDot2 * invSampleFreq;
  quat[2] += qDot3 * invSampleFreq;
  quat[3] += qDot4 * invSampleFreq;

  recipNorm = invSqrt(quat[0] * quat[0] + quat[1] * quat[1] + quat[2] * quat[2] + quat[3] * quat[3]);
  quat[0] *= recipNorm;
  quat[1] *= recipNorm;
  quat[2] *= recipNorm;
  quat[3] *= recipNorm;

  // 输出角度；滚转角按当前安装方向取反。
  att[0] = -atan2(quat[0] * quat[1] + quat[2] * quat[3], 0.5f - quat[1] * quat[1] - quat[2] * quat[2]) ; // rad。
  att[1] =
      asin(constrain(-2.0f * (quat[1] * quat[3] - quat[0] * quat[2]), -0.999999, 0.999999)) ; // rad。
  att[2] = - atan2(quat[1] * quat[2] + quat[0] * quat[3], 0.5f - quat[2] * quat[2] - quat[3] * quat[3]) ; // rad。
}
