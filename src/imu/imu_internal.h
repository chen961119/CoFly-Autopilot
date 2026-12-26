#pragma once
#include "sensors/sensor_processing.h"

CalibrationAccGyroData currentImuCalibration();
bool readImuMeasurements();

// 全局采样与历史值均为 SI：加速度 m/s²，角速度 rad/s。
// 仅供 sensors 模块内部采样和姿态融合使用，业务模块使用统一测量数组。
extern float imuAccel[3];
extern float imuGyro[3];
