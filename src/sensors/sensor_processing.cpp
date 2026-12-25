#include "math/units.h"
#include "parameters/parameter_service.h"
#include "parameters/imu_calibration_integrity.h"
#include "config/aircraft_config.h"
#include "config/serial_config.h"
#include "sensors/sensor_processing.h"
#include "sensors/sensor_calibration.h"
#include "sensors/imu_internal.h"
#include "sensors/imu_sampling.h"
#include "sensors/strain_frame.h"
#include "config/flight_config.h"
#include "system/flight_clock.h"
#if defined(COFLY_BUILD_SIL)
#include <cstring>
FC_Binary_Packet airdata;
CalibrationAccGyroData calAccGyroData;
namespace { CalibrationAccGyroData appliedImuCalibration; }
int32_t imuCalibrationValidParameter = 0, imuCalibrationModelParameter = Imu::calibrationModel;
int32_t imuCalibrationChecksumParameter = 0;
int32_t strain_value[5] = {};
float imuAccel[3];
float imuGyro[3];
float airspeed;

float relativeAngle_raw, relativeAngle_ready, relativeAngle_offset;
#else
#include "system/rtos_sync.h"
#include "math/math_utils.h"
#include "sensors/airspeed_sensor.h"
#include "MT6701.h"
#include <cmath>
#include <cstring>
#include <Wire.h>
#if defined USE_BAROMETER
#include <Adafruit_BMP280.h>
Adafruit_BMP280 bmp(&Wire2);
// 滤波参数
#define FILTER_ALPHA 0.2
float filteredPressure = 101325.0f; // 初始海平面气压(Pa)
float filteredAltitude = 0;
float temp;
float pressure;
bool barometerReady = false;
#endif

// 以 115200 波特率启动应变传感器所用的 StrainSensorSerial。
void beginStrainSensorLink() { StrainSensorSerial.begin(115200); }

// 在启动阶段反复读取 IMU 并迭代姿态滤波器，使姿态估计预热。
// 使用当前驱动的陀螺仪更新频率。
void calibrateAttitude() {
  for (unsigned i = 0; i <= 5 * Imu::gyroHz; ++i) {
    updateFlightClock();
    updateInertialSensors();
    loopRate(Imu::gyroHz);
  }
}

// 传感器测量值由本模块更新，控制器与日志模块读取。
FC_Binary_Packet airdata;
CalibrationAccGyroData calAccGyroData;
namespace { CalibrationAccGyroData appliedImuCalibration; }
int32_t imuCalibrationValidParameter = 0, imuCalibrationModelParameter = Imu::calibrationModel;
int32_t imuCalibrationChecksumParameter = 0;
int32_t strain_value[5] = {};
float imuAccel[3];
float imuGyro[3];
float airspeed;

namespace {
// Only the auxiliary task mutates working. Attitude latches one published copy.
struct AuxiliarySample {
  uint32_t sequence = 0, timeUs = 0, airspeedTimeUs = 0;
  AuxiliarySampleTimes lastValid;
  float airspeed = 0, angleDegrees = 0;
  bool airspeedOk = false, angleOk = false;
  int32_t strain[5]{};
  AirspeedDiagnostics diagnostic{};
};
AuxiliarySample working, published, active;
bool finiteReading(float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7f800000u) != 0x7f800000u;
}
unsigned long last_read_Strain_Time = 0;
unsigned int read_Strain_freq = 10; // 读取应变数据频率
}

// 发送功能码 0x03 的寄存器读取请求。
// 构造应变传感器的 8 字节 Modbus 读取请求并写入 StrainSensorSerial。
// addr 为设备地址，fcode 为功能码，reg 为起始寄存器，num 为寄存器数量。
void sendStrainCommand(uint8_t addr, uint16_t fcode, uint16_t reg,
                       uint16_t num) {

  uint8_t frame[8];

  frame[0] = addr;
  frame[1] = fcode;
  frame[2] = reg >> 8;
  frame[3] = reg & 0xFF;
  frame[4] = num >> 8;
  frame[5] = num & 0xFF;

  uint16_t crc = modbusCrc16(frame, 6);

  frame[6] = crc & 0xFF; // CRC低位
  frame[7] = crc >> 8;   // CRC高位

  // USBSerial.write(frame, 8);
  StrainSensorSerial.write(frame, 8);
}

// 按设定频率请求 10 个寄存器，并在收到足够长的响应时更新五路应变值。
void Strain_read_all() {
  static StrainFrameDecoder decoder;
  const uint32_t now = micros();
  if (now - last_read_Strain_Time >= 1000000u / read_Strain_freq) {
    last_read_Strain_Time = now;
    sendStrainCommand(1, 0x03, 0x0000, 10);
  }
  for (unsigned budget = 64; budget && StrainSensorSerial.available(); --budget) {
    if (decoder.push(static_cast<uint8_t>(StrainSensorSerial.read()), working.strain))
      working.lastValid.strainMs = millis();
  }
}

float relativeAngle_raw, relativeAngle_ready, relativeAngle_offset;

namespace {
MT6701 angleSensor(Wire1);

bool angleReadAttempted = false;
unsigned long angleReadAttemptTime = 0;
constexpr unsigned long ANGLE_RETRY_INTERVAL_US = 20000;
} // namespace


// CUAV MEAS/MS4525 空速计：底板6号口，SCL2=24（TX6）、SDA2=25（RX6）。
static AirspeedSensor airspeedSensor(Wire2);
static bool airspeedZeroReady = false;
#if !COFLY_BUILD_HIL
bool airspeedValid() {
  return active.airspeedOk && micros() - active.airspeedTimeUs <= 100000u;
}

#endif
AirspeedDiagnostics airspeedDiagnostics() { return active.diagnostic; }

static AirspeedDiagnostics readAirspeedDiagnostics() {
  const auto &sample = airspeedSensor.MS4525_param;
  return {airspeedSensor.lastReadBytes, airspeedSensor.lastStatus,
          airspeedSensor.lastPressureCounts, airspeedSensor.lastReadOk,
          airspeedSensor.successfulReads, airspeedSensor.failedReads,
          sample.pressure * PSI_to_Pa, sample.pressure_drift * PSI_to_Pa,
          (sample.pressure - sample.pressure_drift) * PSI_to_Pa, sample.temperature};
}

// 转角零偏由统一参数服务恢复。
void loadRotateSensorOffset() {
  // Already restored and range checked by the unified parameter service.

}
void calibrateAirspeedSensor() {
  if (airspeedSensor.calibrateZero()) {
    airspeedZeroReady = true;
  } else {
    USBSerial.println(F("[AIRSPEED] Startup zero skipped: insufficient fresh samples"));
  }
}

bool readAirspeedCalibrationSample(float &pressure) {
  return airspeedSensor.readFreshPressure(pressure);
}

void applyAirspeedCalibration(float pressure) {
  airspeedSensor.MS4525_param.pressure_drift = pressure;
  airspeedZeroReady = true;
  airspeedSensor.MS4525_param.airspeed = working.airspeed = 0;
  working.airspeedOk = false; // Next normal read publishes a fresh corrected value.
}

namespace {
bool imuCalibrationReady = false;
bool validImuOffsets(const CalibrationAccGyroData &data) {
  float values[IMU_CALIBRATION_OFFSET_COUNT];
  memcpy(values, &data, sizeof(values));
  for (unsigned i = 0; i < 6; ++i) {
    uint32_t bits;
    memcpy(&bits, &values[i], sizeof(bits));
    // 位检查在 -ffast-math 下仍能识别 NaN/Inf。
    if ((bits & 0x7f800000u) == 0x7f800000u) return false;
    const float limit = i < 3 ? 6.0f : 2000.0f;
    if (values[i] < -limit || values[i] > limit) return false;
  }
  return true;
}
} // namespace

bool imuCalibrationValid() { TaskCriticalSection guard; return imuCalibrationReady; }

// 每隔至少 20 ms 从空速驱动刷新一次 airspeed。
bool getairspeed(AirspeedSample &sample) {
  // Calibration owns the 50 Hz pressure reads; a second read can be marked stale.
  if (airspeedCalibrationActive()) return false;
  // 以 50 Hz 更新空速；其他控制周期沿用上次有效测量。
  static unsigned long lastAirspeedRead = 0;
  if (micros() - lastAirspeedRead >= AirspeedPeriodUs) {
    lastAirspeedRead = micros();
    working.airspeed = airspeedSensor.getAirspeed();
    working.airspeedOk = airspeedZeroReady && airspeedSensor.lastReadOk && airspeedSensor.lastStatus == 0 &&
        finiteReading(working.airspeed) && working.airspeed >= 0 && working.airspeed <= 100;
    if (working.airspeedOk) {
      working.airspeedTimeUs = micros();
      working.lastValid.airspeedMs = millis();
    }
    sample = {micros(), working.airspeed, working.airspeedOk};
    return true;
  }
  return false;
}


bool barometerAvailable() {
#if defined USE_BAROMETER
  return barometerReady;
#else
  return false;
#endif
}

// 辅助任务按传感器的待机周期读取温度、气压和高度。
void getbarodata() {
  // 读取气压计温度、气压和按标准海平面气压换算的高度。
#if defined USE_BAROMETER
  static uint32_t lastReadMs = 0;
  const uint32_t now = millis();
  if (!barometerReady || now - lastReadMs < 500u) return;
  lastReadMs = now;
  // 快速读取原始数据
  temp = bmp.readTemperature() + 273.15f;  // K
  pressure = bmp.readPressure(); // Pa
  // 计算海拔高度(国际标准大气模型)
  filteredAltitude = bmp.readAltitude(1013.25);
  if (finiteReading(temp) && finiteReading(pressure) && pressure > 0 && finiteReading(filteredAltitude))
    working.lastValid.barometerMs = millis();
#endif
}


// Startup owns Wire2 initialization; both air-data sensors share SDA2/SCL2.
void initializeAirDataBus() {
  Wire2.setSCL(24);
  Wire2.setSDA(25);
#if defined USE_BAROMETER
  // Adafruit_BMP280 starts Wire2 before probing each address, even on NACK.
  barometerReady = bmp.begin(0x76) || bmp.begin(0x77);
  if (barometerReady) {
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                    Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16,
                    Adafruit_BMP280::FILTER_X16,
                    Adafruit_BMP280::STANDBY_MS_500);
  } else {
    USBSerial.println("BMP280初始化失败!");
  }
#else
  Wire2.begin();
#endif
  Wire2.setClock(100000);
}


// MT6701 接入屏幕所在 Wire1 总线；初始化一次，不在采样时重设总线。
void initializeRotateSensor() {
  Wire1.begin();
  Wire1.setClock(100000);
  working.angleOk = false;
  angleReadAttempted = false;
  getRotateSensor1();
}

bool rotateSensorValid() { return active.angleOk; }

// 每周期读取绝对角，减去本机零点并处理跨越 0/360 度的夹角。
void getRotateSensor1() {
  const unsigned long now = micros();
  if (!working.angleOk && angleReadAttempted &&
      now - angleReadAttemptTime < ANGLE_RETRY_INTERVAL_US) return;
  angleReadAttempted = true;
  angleReadAttemptTime = now;
  float angle;
  working.angleOk = angleSensor.readAngle(angle);
  if (working.angleOk) {
    working.angleDegrees = angle;
    working.lastValid.rotateMs = millis();
  }
}

bool readRotateCalibrationSample(float &degrees) {
  degrees = working.angleDegrees;
  return working.angleOk;
}

void publishAuxiliarySensors() {
  ++working.sequence;
  working.timeUs = micros();
  working.diagnostic = readAirspeedDiagnostics();
  TaskCriticalSection guard;
  published = working;
}

AuxiliarySampleTimes lastAuxiliarySampleTimes() {
  TaskCriticalSection guard;
  return published.lastValid;
}

void latchAuxiliarySensors() {
  {
    TaskCriticalSection guard;
    active = published;
  }
  airspeed = active.airspeed;
  memcpy(strain_value, active.strain, sizeof(strain_value));
  if (active.angleOk) {
    relativeAngle_raw = Units::toRadians(active.angleDegrees);
    relativeAngle_ready = Units::toRadians(MT6701::relativeAngle(active.angleDegrees, relativeAngle_offset));
  }
}

// 验证已恢复的惯性传感器校准参数。
void loadImuCalibration() {
  TaskCriticalSection guard;
  float offsets[IMU_CALIBRATION_OFFSET_COUNT]; memcpy(offsets,&calAccGyroData,sizeof(offsets));
  imuCalibrationReady = imuCalibrationValidParameter == 1 &&
      imuCalibrationModelParameter == Imu::calibrationModel && validImuOffsets(calAccGyroData) &&
      imuCalibrationChecksumParameter == imuCalibrationFingerprint(offsets,imuCalibrationModelParameter);
  if (!imuCalibrationReady) {
    imuCalibrationValidParameter = 0;
  }
  appliedImuCalibration = imuCalibrationReady ? calAccGyroData : CalibrationAccGyroData{};
}

// 用所选 IMU 的首帧加速度初始化姿态四元数。
void initializeInitialAttitude() {
  if (!readImuMeasurements()) return;
  float phi, theta, psi;
  phi = atan2(imuAccel[1], imuAccel[2]); // 滚转角，绕 x 轴。
  theta = atan2(-imuAccel[0], sqrt(imuAccel[1] * imuAccel[1] +
                                 imuAccel[2] * imuAccel[2])); // 俯仰角，绕 y 轴。
  psi = 0;                                                // 无磁力计时偏航角初始化为 0。

  const Eigen::Quaternionf initialAttitude = eulerToQuaternion(phi, theta, psi);
  quat[0] = initialAttitude.w();
  quat[1] = initialAttitude.x();
  quat[2] = initialAttitude.y();
  quat[3] = initialAttitude.z();
}
#endif

#if COFLY_BUILD_HIL
namespace {
bool airspeedReadValid = false;
uint32_t lastValidAirspeedTime = 0;
}

// HIL 注入不能仅覆盖 airspeed，否则控制器会一直走无有效反馈的回退分支。
#include "hil/hil_clock.h"
bool airspeedValid() {
  return airspeedReadValid &&
      static_cast<uint32_t>(interaircraftClockUs() - lastValidAirspeedTime) <= 100000UL;
}
// 模型替代传感器成功采样；保留实飞 0..100 m/s 有效包线与 100 ms 新鲜度判断。
// 每个 PREPARE 恰好发布一次，墙钟等待不改变逻辑新鲜度。
void publishHilAirspeed(float value) {
  airspeed = value;
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  airspeedReadValid = (bits & 0x7f800000u) != 0x7f800000u && value >= 0 && value <= 100;
  if (airspeedReadValid) lastValidAirspeedTime = interaircraftClockUs();
}
#endif

namespace {
PX4LowPassFilter2p angularAccLowpass[3];
float previousRate[3] = {};
unsigned long previousRateTimeUs = 0;
bool havePreviousRate = false;
} // namespace

float ang_vel[3] = {};
float ang_vel_filtered[3] = {};
float ang_acc[3] = {};
float acc[3] = {};

// 差分后的角加速度低通，按 X/Y/Z 顺序配置。
void initializeAngularAccelerationFilters(float hz) {
  constexpr float cutoffHz[] = {100.0f, 20.0f, 100.0f};
  for (unsigned int axis = 0; axis < 3; ++axis) {
    angularAccLowpass[axis].set_cutoff_frequency(hz, cutoffHz[axis]);
    angularAccLowpass[axis].reset(0.0f);
  }
  havePreviousRate = false;
}

// 对连续的控制反馈样本差分并低通，ang_acc 的单位为 rad/s²。
void updateAngularAccelerationWithDt(float interval) {
  constexpr float limitRadS2 = Units::toRadians(3000.0f);
  const bool canDifferentiate = havePreviousRate && interval > 0.0f && interval <= 0.01f;
  for (unsigned int axis = 0; axis < 3; ++axis) {
    const float rate = ang_vel_filtered[axis];
    if (canDifferentiate) {
      const float derivative = (rate - previousRate[axis]) / interval;
      const float acceleration = angularAccLowpass[axis].apply(derivative);
      ang_acc[axis] = constrain(acceleration, -limitRadS2, limitRadS2);
    } else {
      ang_acc[axis] = 0.0f;
    }
    previousRate[axis] = rate;
  }
  havePreviousRate = true;
}

void getAngularACC() {
  const unsigned long now = micros();
  const float interval = (now - previousRateTimeUs) * 1.0e-6f;
  previousRateTimeUs = now;
  updateAngularAccelerationWithDt(interval);
}

#if !defined(COFLY_BUILD_SIL)
CalibrationAccGyroData currentImuCalibration() {
  TaskCriticalSection guard;
  return appliedImuCalibration;
}
#endif
