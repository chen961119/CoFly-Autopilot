#pragma once
#include <stdint.h>

// 只影响 MPU6050。每组保留一个量程，寄存器和读数换算共用这一选择。
// 陀螺仪量程只能启用一项，单位 deg/s。
#define GYRO_250DPS // 当前默认量程
// #define GYRO_500DPS
// #define GYRO_1000DPS
// #define GYRO_2000DPS

// 加速度计量程只能启用一项，单位 g。
#define ACCEL_2G // 当前默认量程
// #define ACCEL_4G
// #define ACCEL_8G
// #define ACCEL_16G


#if (defined(GYRO_250DPS) + defined(GYRO_500DPS) + defined(GYRO_1000DPS) + defined(GYRO_2000DPS)) != 1
#error "Select exactly one MPU6050 gyro range"
#endif
#if (defined(ACCEL_2G) + defined(ACCEL_4G) + defined(ACCEL_8G) + defined(ACCEL_16G)) != 1
#error "Select exactly one MPU6050 accel range"
#endif

namespace Imu {
#if defined(GYRO_250DPS)
constexpr uint8_t gyroRange = 0;
#elif defined(GYRO_500DPS)
constexpr uint8_t gyroRange = 1;
#elif defined(GYRO_1000DPS)
constexpr uint8_t gyroRange = 2;
#else
constexpr uint8_t gyroRange = 3;
#endif

#if defined(ACCEL_2G)
constexpr uint8_t accelRange = 0;
#elif defined(ACCEL_4G)
constexpr uint8_t accelRange = 1;
#elif defined(ACCEL_8G)
constexpr uint8_t accelRange = 2;
#else
constexpr uint8_t accelRange = 3;
#endif

constexpr double gyroScale[] = {131.0, 65.5, 32.8, 16.4};
constexpr double gyroLsbPerDps = gyroScale[gyroRange];
constexpr double accelLsbPerG = 16384 >> accelRange;
} // namespace Imu
