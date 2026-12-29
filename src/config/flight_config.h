#pragma once

// 实板 FreeRTOS 调度追踪。设为 1 写入 SD 卡，设为 0 关闭。HIL 始终关闭。
#ifndef COFLY_RTOS_TRACE
#define COFLY_RTOS_TRACE 0
#endif

// 实飞只使用一个 IMU。切换芯片后需重新标定。
// #define USE_MPU6050_I2C
// #define USE_ICM42688P_I2C
#define USE_BMI088_SPI


#if (defined(USE_BMI088_SPI) + defined(USE_MPU6050_I2C) + defined(USE_ICM42688P_I2C)) != 1
#error "Select exactly one IMU in config/flight_config.h"
#endif

#define USE_SBUS_RX

// CUAV NEO V2 标准版，5GTR7 四线连接。只记录和显示 M8N，不启用 IST8310。
#ifndef USE_GPS_M8N
#define USE_GPS_M8N 1
#endif
