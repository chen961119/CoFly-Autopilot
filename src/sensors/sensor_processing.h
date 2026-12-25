#pragma once

#include <Arduino.h>
#include "sensors/filters.h"

// 外置空速/迎角传感器的打包数据，字段顺序与串口协议保持一致。
#pragma pack(push, 1)
struct FC_Binary_Packet {
  uint8_t head1;
  uint8_t head2;
  float aoa; // 线上 deg；全局 airdata 发布 rad。
  float aos; // 线上 deg；全局 airdata 发布 rad。
  float tas; // m/s。
  uint8_t statA;
  uint8_t statS;
  uint8_t checksum;
};
#pragma pack(pop)

// EEPROM 顺序固定为加速度 XYZ（g）、角速度 XYZ（deg/s）。
struct CalibrationAccGyroData {
  float accBias[3];
  float gyroBias[3];
};
static_assert(sizeof(CalibrationAccGyroData) == 6 * sizeof(float), "IMU calibration layout");

extern FC_Binary_Packet airdata;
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
bool airspeedValid(); // 本次上电已完成校零，且最近一次测量有效、距今不超过 100 ms。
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
  uint32_t airspeedMs = 0, rotateMs = 0, strainMs = 0, barometerMs = 0;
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
constexpr uint32_t AirspeedPeriodUs = 20000u;
struct AirspeedSample {
  uint32_t timeUs;
  float value;
  bool valid;
};
// 有新读取（含失败）才发布，空速标定期间不消费压力数据。
bool getairspeed(AirspeedSample &sample);
// 角加速度估计器的专用滤波初始化；由 initializeControlFilters() 调用。
void initializeAngularAccelerationFilters(float hz);
void getAngularACC();
void getbarodata();
bool barometerAvailable();
void initializeAirDataBus();
void initializeRotateSensor();
bool rotateSensorValid();
void getRotateSensor1();
void publishAuxiliarySensors();
void latchAuxiliarySensors();
void loadRotateSensorOffset();
void calibrateAirspeedSensor();
void calibrateAttitude();

void updateAngularAccelerationWithDt(float sampleDt);
#if COFLY_BUILD_HIL
// 仅 COFLY_BUILD_HIL 构建提供实现；普通模式不调用。
void publishHilAirspeed(float value);
#endif
