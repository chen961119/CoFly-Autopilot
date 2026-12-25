#pragma once
#include "config/flight_config.h"
#include <stdint.h>

#if defined(USE_MPU6050_I2C)
#include "sensors/mpu6050_config.h"
#endif

// 标定型号参与 EEPROM 指纹。编号 1 保持已有标定兼容。
namespace Imu {
#if defined(USE_BMI088_SPI)
constexpr char name[] = "BMI088_SPI";
constexpr int32_t calibrationModel = 1;
constexpr double accelLsbPerG = 5460.0, gyroLsbPerDps = 16.384;
#elif defined(USE_MPU6050_I2C)
constexpr char name[] = "MPU6050_I2C";
constexpr int32_t calibrationModel = 2;
#elif defined(USE_ICM42688P_I2C)
constexpr char name[] = "ICM42688P_I2C";
constexpr int32_t calibrationModel = 3;
constexpr double accelLsbPerG = 2048.0, gyroLsbPerDps = 16.4;
#endif
} // namespace Imu
