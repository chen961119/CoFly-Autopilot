#pragma once
#include <stdint.h>

int32_t &actuatorOutputDebugSetting();
int32_t &controlModeDebugSetting();
int32_t &airspeedDebugSetting();
int32_t &radioDebugSetting();
int32_t &desiredStateDebugSetting();
int32_t &configurationDebugSetting();
int32_t &pidOutputDebugSetting();
int32_t &servoCommandsDebugSetting();
int32_t &loopRateDebugSetting();
int32_t &gyroDebugSetting();
int32_t &accelDebugSetting();
int32_t &attitudeDebugSetting();
int32_t &quaternionDebugSetting();

// Telemetry 统一每 100 ms 调用 runDebugPrints。各项仅在 enabled=1 时尝试入队。
// 最终物理 PWM。
void printActuatorOutput(int enabled = 0);
// initializeInitialControlMode 涉及变量的当前值。
void printControlMode(int enabled = 0);
// 本机空速（m/s）。
void printAirspeed(int enabled = 0);
void printRadioData(int enabled = 0);
void printDesiredState(int enabled = 0);
void printConfigurationData(int enabled = 0);
void printPIDoutput(int enabled = 0);
void printServoCommands(int enabled = 0);
void printLoopRate(int enabled = 0);
void printGyroData(int enabled = 0);
void printAccelData(int enabled = 0);
void printRollPitchYaw(int enabled = 0);
void printQuaternion(int enabled = 0);

// Telemetry 按各 Debug 开关格式化最近一次控制周期发布的状态。
bool debugPrintsEnabled();
void runDebugPrints();
