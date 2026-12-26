#pragma once

#include <Arduino.h>
#include "sensors/filters.h"
#include "sensors/airspeed_filter.h"

// EEPROM 顺序固定为加速度 XYZ（g）、角速度 XYZ（deg/s）。
struct CalibrationAccGyroData {
  float accBias[3];
  float gyroBias[3];
};
static_assert(sizeof(CalibrationAccGyroData) == 6 * sizeof(float), "IMU calibration layout");

extern CalibrationAccGyroData calAccGyroData;
extern int32_t imuCalibrationValidParameter, imuCalibrationModelParameter;
extern int32_t imuCalibrationChecksumParameter;
// 持久化标定参数保持度制；不是运行时物理状态。
extern float relativeAngle_offset;
// 五路应变原始测量值，顺序与传感器报文通道 1～5 一致。
extern int32_t strain_value[5];

void sendStrainCommand(uint8_t addr, uint16_t fcode, uint16_t reg,
                       uint16_t num);
// 传感器读取函数更新下方共享的测量值，调用方不持有硬件接口。
void Strain_read_all();

// MT6701 原始绝对角和归零后的相对角，均为 rad。
extern float relativeAngle_raw, relativeAngle_ready;
extern float airspeed; // 空速管换算值，m/s；保持未低通的数据用于日志/诊断。
// Snapshot of the last sensor read; retrieving this does not access I2C.
struct AirspeedDiagnostics {
  uint8_t receivedBytes, status;
  uint16_t pressureCounts;
  bool readOk;
  uint32_t successfulReads, failedReads;
  float pressurePa, zeroPa, differentialPa, temperatureC;
};
AirspeedDiagnostics airspeedDiagnostics();
// Local millis() of the last successful measurement. Diagnostic data only.
struct AuxiliarySampleTimes {
  uint32_t airspeedMs = 0, rotateMs = 0, strainMs = 0;
  // Pressure can be present before a zero exists. Never infer wiring from speed.
  uint32_t airspeedRxMs = 0, pressureMs = 0;
  bool airspeedZeroed = false;
  float rotateZero = 0;
};
AuxiliarySampleTimes lastAuxiliarySampleTimes();
// 统一测量接口：三轴顺序 X/Y/Z；角速度 rad/s、角加速度 rad/s²、加速度 m/s²。
// X 轴方向与原控制/日志使用方向一致；安装轴映射在传感器层完成。
extern float ang_vel[3];
// 所有控制器共用的三轴角速度反馈，经 40 Hz 二阶低通滤波，单位 rad/s。
extern float ang_vel_filtered[3];
extern float ang_acc[3];
extern float acc[3];
// 每个陀螺仪样本推进一次反馈滤波。批次末再对外发布。
void updateSensorMeasurements(bool reset = false);
// 直接读取一组样本用于预热，运行中由 IMU 任务按批次处理。
void updateInertialSensors();

void beginStrainSensorLink();
void loadImuCalibration();
bool imuCalibrationValid();
void initializeInitialAttitude();
// 校零期间只读取标定压力，向空速滤波器提交无效值。
AirspeedReading readAirspeedSensor();
// 角加速度估计器的专用滤波初始化；由 initializeControlFilters() 调用。
void initializeAngularAccelerationFilters(float hz);
void getAngularACC();
// Startup probes once, before the optional acquisition tasks are created.
struct AuxiliarySensorPresence {
  bool airspeed, rotate;
};
void initializeAuxiliarySensors();
AuxiliarySensorPresence detectedAuxiliarySensors();
bool rotateSensorValid();
void getRotateSensor1();
void latchAuxiliarySensors();
void calibrateAirspeedSensor();
void calibrateAttitude();

void updateAngularAccelerationWithDt(float sampleDt);
