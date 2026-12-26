#pragma once

#include <Arduino.h>

// 二阶巴特沃斯低通滤波器，按 PX4 的系数计算方式实现。
class PX4LowPassFilter2p {
public:
  // 采样频率和截止频率均为 Hz；截止频率非正时直通。
  void set_cutoff_frequency(float sample_freq, float cutoff_freq);
  float apply(float sample);
  // 配置或中断后，下一次 apply 会用该样本初始化稳态。
  void clear() { initialized = false; }

private:
  bool initialized = false;
  float initialSample = 0.0f;
  float _a1{0.0f}, _a2{0.0f};
  float _b0{1.0f}, _b1{0.0f}, _b2{0.0f};
  float _delay_element_1{0.0f}, _delay_element_2{0.0f};
};

// 欧拉角为 rad；四元数无量纲。
// 姿态角单位 rad，顺序为滚转/俯仰/偏航。
extern float att[3];
// Madgwick 姿态四元数，顺序 W/X/Y/Z，沿用现有姿态解算约定。
extern float quat[4];

void initializeControlFilters(float hz = 500);
// 每个原始角速度样本只推进一次，批量处理时保持滤波历史。
void updateAngularVelocityFilters();
// 使用飞行时钟中的 dt（秒）更新姿态。
void Madgwick();
void Madgwick6DOF(float gx, float gy, float gz, float ax, float ay, float az,
                  float invSampleFreq);
