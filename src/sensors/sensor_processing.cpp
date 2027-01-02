#include "math/units.h"
#include "parameters/parameter_service.h"
#include "parameters/imu_calibration_integrity.h"
#include "config/aircraft_config.h"
#include "config/serial_config.h"
#include "sensors/sensor_processing.h"
#include "sensors/sensor_calibration.h"
#include "imu/imu_internal.h"
#include "imu/imu_sampling.h"
#include "config/flight_config.h"
#include "system/flight_clock.h"
#if defined(COFLY_BUILD_SIL)
#include <cstring>
CalibrationAccGyroData calAccGyroData;
namespace { CalibrationAccGyroData appliedImuCalibration; }
int32_t imuCalibrationValidParameter = 0, imuCalibrationModelParameter = Imu::calibrationModel;
int32_t imuCalibrationChecksumParameter = 0;
float imuAccel[3];
float imuGyro[3];
float airspeed;

float relativeAngle_raw, relativeAngle_ready, relativeAngle_offset;
#else
#include "tasks/shared_state.h"
#include "math/math_utils.h"
#include "air_sensor/airspeed_sensor.h"
#include "MT6701.h"
#include <cmath>
#include <cstring>
#include <Wire.h>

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
CalibrationAccGyroData calAccGyroData;
namespace { CalibrationAccGyroData appliedImuCalibration; }
int32_t imuCalibrationValidParameter = 0, imuCalibrationModelParameter = Imu::calibrationModel;
int32_t imuCalibrationChecksumParameter = 0;
float imuAccel[3];
float imuGyro[3];
float airspeed;

namespace {
// 各传感器只发布自己的字段，Logger 在一次短临界区内获取整份快照。
struct AuxiliarySample {
  AuxiliarySampleTimes lastValid;
  float airspeed = 0, angleDegrees = 0;
  bool angleOk = false;
  AirspeedDiagnostics diagnostic{};
};
AuxiliarySample published, active;
bool finiteReading(float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7f800000u) != 0x7f800000u;
}
}

float relativeAngle_raw, relativeAngle_ready, relativeAngle_offset;

namespace {
MT6701 angleSensor(Wire1);
AuxiliarySensorPresence detected{};
unsigned long angleReadAttemptTime = 0;
constexpr unsigned long ANGLE_RETRY_INTERVAL_US = 20000;
} // namespace


// CUAV MEAS/MS4525 空速计：底板6号口，SCL2=24（TX6）、SDA2=25（RX6）。
static AirspeedSensor airspeedSensor(Wire2);
static bool airspeedZeroReady = false;
AirspeedDiagnostics airspeedDiagnostics() { return active.diagnostic; }

static AirspeedDiagnostics readAirspeedDiagnostics() {
  const auto &sample = airspeedSensor.MS4525_param;
  return {airspeedSensor.lastReadBytes, airspeedSensor.lastStatus,
          airspeedSensor.lastPressureCounts, airspeedSensor.lastReadOk, airspeedSensor.receivedAny,
          airspeedSensor.successfulReads, airspeedSensor.failedReads,
          airspeedSensor.staleReads, airspeedSensor.statusErrors,
          airspeedSensor.railErrors, airspeedSensor.pairErrors, airspeedSensor.lateReads,
          sample.pressure * PSI_to_Pa, sample.pressure_drift * PSI_to_Pa,
          (sample.pressure - sample.pressure_drift) * PSI_to_Pa, sample.temperature};
}

// AirspeedSensor owns Wire2. Publish from existing reads, including calibration reads.
static void publishPressure(const AirspeedDiagnostics &diagnostic) {
  published.diagnostic = diagnostic;
  if (diagnostic.receivedAny) published.lastValid.airspeedRxMs = millis();
  if (diagnostic.readOk)
    published.lastValid.pressureMs = published.lastValid.airspeedRxMs;
}

void calibrateAirspeedSensor() {
  if (airspeedSensor.calibrateZero()) {
    airspeedZeroReady = true;
  } else {
    USBSerial.println(F("[AIRSPEED] Startup zero skipped: insufficient fresh samples"));
  }
  publishPressure(readAirspeedDiagnostics()); // 其他采集与日志任务尚未启动。
}

bool readAirspeedCalibrationSample(float &pressure) {
  const bool fresh = airspeedSensor.readFreshPressure(pressure);
  const auto diagnostic = readAirspeedDiagnostics();
  SharedStateGuard guard;
  publishPressure(diagnostic);
  return fresh;
}

void applyAirspeedCalibration(float pressure) {
  airspeedSensor.MS4525_param.pressure_drift = pressure;
  const auto diagnostic = readAirspeedDiagnostics();
  SharedStateGuard guard;
  airspeedZeroReady = true;
  published.diagnostic = diagnostic;
  published.airspeed = 0;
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

bool imuCalibrationValid() { SharedStateGuard guard; return imuCalibrationReady; }

// 由 AirspeedSensor 唯一调度。周期内不再二次按 micros() 限频。
DifferentialPressureReading readAirspeedSensor() {
  const bool fresh = airspeedSensor.readMS4525();
  const auto diagnostic = readAirspeedDiagnostics();
  const float pa = diagnostic.differentialPa;
  const bool valid = airspeedZeroReady && fresh && finiteReading(pa) &&
                     pa >= -MaxAirspeedPressurePa && pa <= MaxAirspeedPressurePa;
  // 校零未完成时明确禁用反馈。已校零后，驱动拒收的帧只算一次缺样。
  const DifferentialPressureReading sample{micros(), pa, valid, airspeedZeroReady && !fresh};
  const float speed = valid ? airspeedFromPressure(pa) : 0.f;
  SharedStateGuard guard;
  publishPressure(diagnostic);
  if (valid) {
    published.airspeed = speed; // 日志保留未滤波值，控制使用带符号差压。
    published.lastValid.airspeedMs = millis();
  }
  return sample;
}

static bool readRotateAngle() {
  angleReadAttemptTime = micros();
  float angle;
  const bool valid = angleSensor.readAngle(angle);
  SharedStateGuard guard;
  published.angleOk = valid;
  if (valid) {
    published.angleDegrees = angle;
    published.lastValid.rotateMs = millis();
  }
  return valid;
}

AuxiliarySensorPresence detectedAuxiliarySensors() { return detected; }

// Startup owns both buses during detection. A missing device is left alone until reboot.
void initializeAuxiliarySensors() {
  Wire2.setSCL(24);
  Wire2.setSDA(25);
  Wire2.begin();
  Wire2.setClock(100000);
  Wire1.begin();
  Wire1.setClock(100000);

  // Require a complete reply. A stale pressure frame still identifies a connected
  // sensor, but only fresh pressure may enter the subsequent zero calibration.
  for (unsigned attempt = 0; attempt < 3; ++attempt) {
    if (attempt) delay(5);
    if (!detected.airspeed && airspeedSensor.probe()) {
      detected.airspeed = true;
      publishPressure(readAirspeedDiagnostics());
    }
    if (!detected.rotate) detected.rotate = readRotateAngle();
    if (detected.airspeed && detected.rotate) break;
  }
}

bool rotateSensorValid() { return active.angleOk; }

// 每周期读取绝对角，减去本机零点并处理跨越 0/360 度的夹角。
void getRotateSensor1() {
  if (!published.angleOk && micros() - angleReadAttemptTime < ANGLE_RETRY_INTERVAL_US) return;
  readRotateAngle();
}

bool readRotateCalibrationSample(float &degrees) {
  SharedStateGuard guard;
  degrees = published.angleDegrees;
  return published.angleOk;
}

AuxiliarySampleTimes lastAuxiliarySampleTimes() {
  SharedStateGuard guard;
  auto result = published.lastValid;
  result.airspeedZeroed = airspeedZeroReady;
  result.rotateZero = relativeAngle_offset;
  return result;
}

float freshLocalAirspeed() {
  // 直接读采集任务发布的值，不依赖 Logger 是否运行。
  SharedStateGuard guard;
  const uint32_t ageMs = uint32_t(millis()) - published.lastValid.airspeedMs;
  return airspeedZeroReady && ageMs <= AirspeedTimeoutUs / 1000u ? published.airspeed : -1.0f;
}

void latchAuxiliarySensors() {
  {
    SharedStateGuard guard;
    active = published;
  }
  airspeed = active.airspeed;
  if (active.angleOk) {
    relativeAngle_raw = Units::toRadians(active.angleDegrees);
    relativeAngle_ready = Units::toRadians(MT6701::relativeAngle(active.angleDegrees, relativeAngle_offset));
  }
}

// 验证已恢复的惯性传感器校准参数。
void loadImuCalibration() {
  SharedStateGuard guard;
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
      // 无有效差分时只记录角速度，后续用第一对连续样本初始化低通。
      angularAccLowpass[axis].clear();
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
  SharedStateGuard guard;
  return appliedImuCalibration;
}
#endif
