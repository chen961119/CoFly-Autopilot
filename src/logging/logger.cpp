#include "math/units.h"
#include "radio_comm/radio_comm.h"
#include "control/control_output.h"
#include "control/control_modes.h"
#include "control/control_pipeline.h"
#include "parameters/control_parameters.h"
#include "logging/logger.h"
#include "ground_station_service/sd_file_service.h"
#include "actuators/actuator_output.h"
#include "config/serial_config.h"
#include "control/command_generation.h"
#include "system/flight_clock.h"
#include "sensors/sensor_processing.h"
#include "logging/flight_service_sample.h"
#include "logging/flight_storage.h"
#include "diagnostics/rtos_trace.h"
#include "logging/parameter_storage.h"
#include "system/flight_lock.h"
#include "system/device_reboot.h"
#include "system/rtos_sync.h"
#include "interaircraft_comm/interaircraft_comm.h"
#if COFLY_BUILD_HIL
#include "hil/hil_output.h"
#endif
#include <FreeRTOS.h>
#include <task.h>
#include <queue.h>
#include <semphr.h>
#include <atomic>
#include <SD.h>

using ControlParameters::configurationControlScale;

namespace
{

  // SD 卡日志状态。
  char filename_sd[20];
  FsFile dataFile;
  bool sdReady = false;
  std::atomic<LoggerStatus> status{LoggerStatus::NoCard};
  unsigned int fileNumber = 0;
  unsigned long fileCycle = 0;
  String dataString = "";
  bool headerWritten = false;
  std::atomic<bool> logFileOpen{false};
  std::atomic<uint32_t> writeFailures{0};
  std::atomic<TaskHandle_t> storageTask{nullptr};
  FlightServiceSample latestSample{};
  struct StorageRequest {
    StorageOperation operation;
    void *context;
    bool result;
    SemaphoreHandle_t done;
  };
  constexpr unsigned logDepth = 16;
  StaticQueue_t logQueueState, requestQueueState;
  alignas(FlightServiceSample) uint8_t logBuffer[logDepth * sizeof(FlightServiceSample)];
  alignas(StorageRequest *) uint8_t requestBuffer[sizeof(StorageRequest *)];
  QueueHandle_t logQueue, requestQueue;
  StaticSemaphore_t wakeState;
  SemaphoreHandle_t storageWakeSignal;
  std::atomic<uint32_t> drops{0};
  void writeSample(const FlightServiceSample &sample);
  void stopFailedLog() {
    ++writeFailures;
    logFileOpen = false;
    status = LoggerStatus::Error;
    if (dataFile.isOpen()) dataFile.close();
  }

  // Only recover the file created exclusively by this boot. The saved offset
  // is the end of the last complete row, never a position guessed by scanning.
  bool reopenLog(uint64_t start, size_t maxTail) {
    if (dataFile.isOpen()) dataFile.close();
    if (!dataFile.open(&SD.sdfs, filename_sd, O_RDWR)) return false;
    const uint64_t size = dataFile.fileSize();
    if (size < start || size - start > maxTail) return false;
    if (start && (!dataFile.seekSet(start - 1) || dataFile.read() != '\n')) return false;
    return dataFile.curPosition() == start;
  }

  void syncLog() {
    if (!logFileOpen || dataFile.sync()) return;
    ++writeFailures;
    const uint64_t end = dataFile.curPosition();
    // A sync failure doesn't establish that the row was lost. Never resend it.
    if (!dataFile.sync() || !reopenLog(end, 0)) stopFailedLog();
  }

  void drainLogQueue() {
    FlightServiceSample sample;
    for (unsigned i = 0; i < logDepth && xQueueReceive(logQueue, &sample, 0) == pdTRUE; ++i)
      writeSample(sample);
  }

  // 扫描 SD 卡中 datalogNNN.csv 文件，选择下一个 1～999 的日志编号。
  bool findNextFileNumber()
  {
    File root = SD.open("/");
    if (!root || !root.isDirectory()) return false;
    fileNumber = 0;
    while (true)
    {
      File entry = root.openNextFile();
      if (!entry)
        break;

      String name = entry.name();
      name.toLowerCase();
      if (name.length() == 14 && name.startsWith("datalog") && name.endsWith(".csv"))
      {
        // 提取编号部分
        String numStr = name.substring(7, 10); // 从第8个字符开始取3位

        // 验证是否为纯数字
        bool valid = true;
        for (uint8_t i = 0; i < 3; i++)
        {
          if (!isDigit(numStr.charAt(i)))
          {
            valid = false;
            break;
          }
        }

        if (valid)
        {
          uint16_t num = numStr.toInt();
          if (num > fileNumber)
          {
            fileNumber = num;
          }
        }
      }
      entry.close();
    }
    root.close();

    if (fileNumber >= 999) return false;
    ++fileNumber;
    return true;
  }

} // namespace

// 初始化 SD 卡，并创建带表头的新日志文件。
void initializeLogger()
{
  headerWritten = false;
  // Some cards need time to return to their startup state after a warm reset.
  // Retry only during setup; never stall the flight loop trying to remount SD.
  for (unsigned attempt = 0; attempt < 3; ++attempt)
  {
    if (attempt)
    {
      SD.sdfs.end();
      delay(100);
    }
    sdReady = SD.begin(BUILTIN_SDCARD);
    if (sdReady)
      break;
  }
  if (!sdReady)
  {
    USBSerial.println("Card failed, or not present");
    return;
  }
  else
  {
    USBSerial.println("card initialized.");
  }
  if (!findNextFileNumber()) {
    status = LoggerStatus::Error;
    ++writeFailures;
    return;
  }
  snprintf(filename_sd, sizeof(filename_sd), "datalog%03u.csv", fileNumber);
  // Never append to a file from another boot, even if directory enumeration failed.
  constexpr oflag_t createFlags = O_RDWR | O_CREAT | O_EXCL;
  if (!dataFile.open(&SD.sdfs, filename_sd, createFlags)) {
    ++writeFailures;
    if (!dataFile.open(&SD.sdfs, filename_sd, createFlags)) {
      stopFailedLog();
      USBSerial.println("Error opening datalog.csv");
      return;
    }
  }
  logFileOpen = true;
  status = LoggerStatus::Checking;
  USBSerial.print("新建日志文件：");
  USBSerial.println(filename_sd);
}

bool loggerSdReady() { return sdReady; }
LoggerStatus loggerStatus() {
  const auto state = status.load();
  if ((state == LoggerStatus::Checking || state == LoggerStatus::Recording) &&
      sdFileSessionActive()) return LoggerStatus::Paused;
  return state;
}
void flushLogger()
{
  runStorageOperation([](void *) {
#if COFLY_RTOS_TRACE && !COFLY_BUILD_HIL
    RtosTrace::finish();
#endif
    drainLogQueue();
    syncLog();
    return true;
  }, nullptr);
}

unsigned int loggerFileNumber() { return fileNumber; }
uint16_t failedLogNumber() {
  return status.load() == LoggerStatus::Error && filename_sd[0] ? fileNumber : 0;
}

namespace
{
  // 表头和数据共用同一份字段清单，避免列名与数值错位。
  class CsvLogWriter {
  public:
    explicit CsvLogWriter(bool header) : header(header) { dataString = ""; }

    template <typename T>
    void field(const char *name, T value) {
      if (!first) dataString += ',';
      first = false;
      if (header) dataString += name;
      else appendValue(value);
    }

    template <typename T, size_t N>
    void array(const char *name, const T (&values)[N]) {
      for (size_t i = 0; i < N; ++i) {
        if (header) {
          const String column = String(name) + '[' + String(i) + ']';
          field(column.c_str(), values[i]);
        } else {
          field(nullptr, values[i]);
        }
      }
    }

  private:
    template <typename T>
    void appendValue(T value) { dataString += String(value); }
    void appendValue(float value) { dataString += String(value, 6); }
    void appendValue(PitchController value) { dataString += String(static_cast<int>(value)); }

    bool header;
    bool first = true;
  };

  void buildLoggerRecord(const FlightServiceSample &sample, bool header) {
    CsvLogWriter writer(header);
#define LOG_FIELD(value) writer.field(#value, sample.value)
#define LOG_ARRAY(value) writer.array(#value, sample.value)

    // 1. 本周期时间戳（us）与循环间隔（s）。
    LOG_FIELD(current_time);
    LOG_FIELD(dt);

    // 2. 本机传感器发布值和滤波值。
    LOG_ARRAY(quat);
    LOG_ARRAY(att);
    LOG_ARRAY(ang_vel);
    LOG_ARRAY(ang_vel_filtered);
    LOG_ARRAY(ang_acc);
    LOG_ARRAY(acc);
    LOG_FIELD(airspeed);
    LOG_FIELD(relativeAngle_raw);
    LOG_FIELD(relativeAngle_ready);
    writer.field("rotateSensorValid()", sample.rotateValid);

    // 3. 控制实际使用的八路归一化遥控指令，范围 [-1, 1]。
    writer.field("radio_channel1_normalized", sample.radioNormalized[0]);
    writer.field("radio_channel2_normalized", sample.radioNormalized[1]);
    writer.field("radio_channel3_normalized", sample.radioNormalized[2]);
    writer.field("radio_channel4_normalized", sample.radioNormalized[3]);
    writer.field("radio_channel5_normalized", sample.radioNormalized[4]);
    writer.field("radio_channel6_normalized", sample.radioNormalized[5]);
    writer.field("radio_channel7_normalized", sample.radioNormalized[6]);
    writer.field("radio_channel8_normalized", sample.radioNormalized[7]);

    // 4. 本机最终物理 PWM，单位 us。
    LOG_ARRAY(ActuatorOutput);

    // 5. 模式变量和构型控制输出系数参数。
    LOG_FIELD(currentFlightMode);
    LOG_FIELD(previousFlightMode);
    LOG_FIELD(activePitchController);
    LOG_FIELD(previousPitchController);
    LOG_FIELD(mixerStrategyCommand);
    LOG_FIELD(configurationControlScale);
    LOG_FIELD(configurationAngle);
    LOG_FIELD(brakeEnabled);
    LOG_FIELD(controlModeChanged);


    // 6. 主机遥控直通输入与物理目标；targets 的单位不随模式变化。
    LOG_ARRAY(manual_input);
    LOG_FIELD(targets.roll);
    LOG_FIELD(targets.pitch);
    LOG_FIELD(targets.yawRate);
    LOG_FIELD(targets.throttle);
    LOG_ARRAY(targets.configuration);

    // 7. 各控制器输出，顺序与 control_output.h 的声明一致。
    LOG_FIELD(equivalentRollControlOutput.pidOutput);
    LOG_FIELD(equivalentRollControlOutput.filteredPidOutput);
    LOG_FIELD(equivalentRollControlOutput.filteredPidOutputDerivative);
    LOG_FIELD(equivalentRollControlOutput.equivalentRollAngle);
    LOG_FIELD(equivalentRollControlOutput.rateTarget);
    LOG_FIELD(equivalentRollControlOutput.equivalentRollRate);
    LOG_FIELD(segmentedRollControlOutput.selected);
    LOG_FIELD(segmentedRollControlOutput.valid);
    LOG_ARRAY(segmentedRollControlOutput.angleTarget);
    LOG_ARRAY(segmentedRollControlOutput.angleMean);
    LOG_ARRAY(segmentedRollControlOutput.rateTarget);
    LOG_ARRAY(segmentedRollControlOutput.rateMean);
    LOG_ARRAY(segmentedRollControlOutput.pidOutputs);
    LOG_FIELD(pitchPidControlOutput.pidOutput);
    LOG_FIELD(pitchPidControlOutput.rateTarget);
    LOG_FIELD(pitchIndiControlOutput.q_dot_ref);
    LOG_FIELD(pitchIndiControlOutput.q_ref);
    LOG_FIELD(pitchIndiControlOutput.q_f);
    LOG_FIELD(pitchIndiControlOutput.isValid);
    LOG_FIELD(pitchIndiControlOutput.indiOutput);
    LOG_FIELD(pitchIndiControlOutput.q_dot_meas);
    LOG_FIELD(pitchIndiControlOutput.delta_e_cmd);
    LOG_FIELD(pitchIndiControlOutput.delta_e_hat);
    LOG_FIELD(rollDampingControlOutput.dampingCommand);
    LOG_FIELD(rollDampingControlOutput.rateTarget);
    LOG_FIELD(yawRateControlOutput.pidOutput);
    LOG_FIELD(yawRateControlOutput.proportionalTerm);
    LOG_FIELD(yawRateControlOutput.integralTerm);
    LOG_FIELD(yawRateControlOutput.derivativeTerm);
    LOG_FIELD(yawRateControlOutput.feedforwardTerm);
    LOG_FIELD(yawRateControlOutput.rateTarget);
    LOG_FIELD(throttleControlOutput.throttleCommand);
    LOG_FIELD(throttleControlOutput.airspeedTarget);
    LOG_FIELD(throttleControlOutput.filteredAirspeed);
    LOG_FIELD(throttleControlOutput.airspeedError);
    LOG_FIELD(throttleControlOutput.integralTerm);
    LOG_FIELD(throttleControlOutput.speedControlActive);
    LOG_ARRAY(configurationControlOutput.pidOutputs);
    LOG_ARRAY(configurationControlOutput.angleErrors);
    LOG_ARRAY(configurationControlOutput.measuredAngles);
    LOG_ARRAY(configurationControlOutput.measuredRates);
    LOG_ARRAY(configurationControlOutput.rateTargets);

    // 8. 本机混控/融合后的逻辑指令，保留 PWM 映射前的实际值。
    writer.field("commands.local.aileron1", sample.local.aileron1);
    writer.field("commands.local.aileron2", sample.local.aileron2);
    writer.field("commands.local.elevator", sample.local.elevator);
    writer.field("commands.local.throttle", sample.local.throttle);
    writer.field("commands.local.rudder", sample.local.rudder);

    // 9. 保持原列顺序，追加 B～G 的滚转角、俯仰角和滚转角速度。
    for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
      if (header) {
        const String name = String("wingAttitude[") + String(i) + ']';
        writer.array(name.c_str(), sample.wingAttitude[i]);
      } else {
        writer.array(nullptr, sample.wingAttitude[i]);
      }
    }
    LOG_ARRAY(wingRollRate);

    // Each side is a physical UART. Peer times use the adjacent board's clock.
    LOG_FIELD(linkTimes.left.localSendUs);
    LOG_FIELD(linkTimes.left.localReceiveUs);
    LOG_FIELD(linkTimes.left.peerSendUs);
    LOG_FIELD(linkTimes.left.peerReceiveUs);
    LOG_FIELD(linkTimes.right.localSendUs);
    LOG_FIELD(linkTimes.right.localReceiveUs);
    LOG_FIELD(linkTimes.right.peerSendUs);
    LOG_FIELD(linkTimes.right.peerReceiveUs);

#undef LOG_ARRAY
#undef LOG_FIELD
  }

  bool writeRow() {
    return dataFile.println(dataString.c_str()) == dataString.length() + 2 && !dataFile.getWriteError();
  }

  bool readBack(const String &expected) {
    alignas(4) char buffer[512];
    size_t offset = 0;
    while (offset < expected.length()) {
      const size_t remaining = expected.length() - offset;
      const size_t count = remaining < sizeof(buffer) ? remaining : sizeof(buffer);
      if (dataFile.read(buffer, count) != static_cast<int>(count) ||
          memcmp(buffer, expected.c_str() + offset, count) != 0) return false;
      offset += count;
    }
    return dataFile.curPosition() == dataFile.fileSize();
  }

  bool appendCsvLine() {
    const uint64_t start = dataFile.curPosition();
    if (writeRow()) return true;
    ++writeFailures;
    // Only remove bytes belonging to this failed row. Nothing before start
    // may be modified. Rebuild neither the header nor the sample.
    const size_t length = dataString.length() + 2;
    if (reopenLog(start, length)) {
      if (dataFile.fileSize() == start + length) {
        // A sticky error may accompany an actually complete row. Keep it once.
        dataString += "\r\n";
        if (dataString.length() == length && readBack(dataString)) return true;
      } else if (dataFile.fileSize() == start || dataFile.truncate(start)) {
        if (writeRow()) return true;
        // Best effort to leave a complete CSV even on a second short write.
        const uint64_t end = dataFile.fileSize();
        if (end > start && end < start + length) dataFile.truncate(start);
      }
    }
    stopFailedLog();
    return false;
  }

  bool writeAndVerifyHeader(const FlightServiceSample &sample) {
    buildLoggerRecord(sample, true);
    const size_t length = dataString.length();
    dataString += "\r\n";
    if (!length || dataString.length() != length + 2) return false;
    if (dataFile.write(dataString.c_str(), dataString.length()) != dataString.length() ||
        dataFile.getWriteError() || !dataFile.sync() || !dataFile.close()) return false;
    if (!dataFile.open(&SD.sdfs, filename_sd, O_RDWR) ||
        dataFile.fileSize() != dataString.length()) return false;

    // 读完时文件指针正好在表头末尾，后续直接顺序写数据行。
    return readBack(dataString);
  }
  bool writeLoggerHeader(const FlightServiceSample &sample) {
    if (headerWritten) return true;
    if (!writeAndVerifyHeader(sample)) {
      ++writeFailures;
      // No data rows exist until the header passes the complete read-back.
      if (!reopenLog(0, dataString.length()) ||
          (dataFile.fileSize() && !dataFile.truncate(0)) ||
          !writeAndVerifyHeader(sample)) {
        stopFailedLog();
        return false;
      }
    }
    status = LoggerStatus::Recording;
    headerWritten = true;
    return true;
  }
} // namespace

void copyFlightServiceSample(FlightServiceSample &destination) {
  TaskCriticalSection guard;
  destination = latestSample;
}

namespace {
// 实飞由 Logger 在临界区内读取。HIL 在已提交的仿真步上同步读取。
void captureFlightServices(FlightServiceSample &s, const ControlSample *mixed) {
  const ImuFeedback *mixedImu = mixed ? &mixed->imu : nullptr;
  s.current_time = mixedImu ? current_time : micros();
  s.sampledMs = millis();
  s.dt = mixedImu ? dt : 0.0f;
  memcpy(s.quat, mixedImu ? mixedImu->quat : quat, sizeof(s.quat));
  memcpy(s.att, mixedImu ? mixedImu->att : att, sizeof(s.att));
  memcpy(s.ang_vel, mixedImu ? mixedImu->ang_vel : ang_vel, sizeof(s.ang_vel));
  memcpy(s.ang_vel_filtered, mixedImu ? mixedImu->ang_vel_filtered : ang_vel_filtered, sizeof(s.ang_vel_filtered));
  memcpy(s.ang_acc, mixedImu ? mixedImu->ang_acc : ang_acc, sizeof(s.ang_acc));
  memcpy(s.acc, mixedImu ? mixedImu->acc : acc, sizeof(s.acc));
  memcpy(s.ActuatorOutput, ActuatorOutput, sizeof(s.ActuatorOutput));
  memcpy(s.manual_input, manual_input, sizeof(s.manual_input));
  s.airspeed = airspeed;
  s.relativeAngle_raw = relativeAngle_raw;
  s.relativeAngle_ready = relativeAngle_ready;
  s.currentFlightMode = currentFlightMode;
  s.previousFlightMode = previousFlightMode;
  s.activePitchController = activePitchController;
  s.previousPitchController = previousPitchController;
  s.mixerStrategyCommand = mixerStrategyCommand;
  s.configurationControlScale = configurationControlScale;
  s.configurationAngle = Units::toRadians(ControlParameters::configurationAngle);
  s.brakeEnabled = brakeEnabled;
  s.controlModeChanged = controlModeChanged;
  s.targets = targets;
  s.equivalentRollControlOutput = equivalentRollControlOutput;
  s.segmentedRollControlOutput = segmentedRollControlOutput;
  s.pitchPidControlOutput = pitchPidControlOutput;
  s.pitchIndiControlOutput = pitchIndiControlOutput;
  s.rollDampingControlOutput = rollDampingControlOutput;
  s.yawRateControlOutput = yawRateControlOutput;
  s.throttleControlOutput = throttleControlOutput;
  s.configurationControlOutput = configurationControlOutput;
  s.local = commands.local;
  s.rotateValid = rotateSensorValid();
  s.locked = isFlightLocked();
  s.radioValid = radioInputValid();
  s.leftFresh = isSensorDataFresh(true);
  s.rightFresh = isSensorDataFresh(false);
  s.airspeedStatus = airspeedDiagnostics();
  s.linkTimes = lastLinkLogTimes();
  const int raw[] = {radio_channel1_raw, radio_channel2_raw, radio_channel3_raw, radio_channel4_raw,
                     radio_channel5_raw, radio_channel6_raw, radio_channel7_raw, radio_channel8_raw};
  const float normalized[] = {radio_channel1_normalized, radio_channel2_normalized, radio_channel3_normalized, radio_channel4_normalized,
                              radio_channel5_normalized, radio_channel6_normalized, radio_channel7_normalized, radio_channel8_normalized};
  memcpy(s.radioRaw, raw, sizeof(raw));
  memcpy(s.radioNormalized, normalized, sizeof(normalized));
  const float *const attitudes[] = {att_B, att_C, att_D, att_E, att_F, att_G};
  const float rates[] = {ang_vel_B[0], ang_vel_C[0], ang_vel_D[0], ang_vel_E[0], ang_vel_F[0], ang_vel_G[0]};
  for (unsigned i = 0; i < CONTROL_AIRCRAFT_SLOTS; ++i) {
    const float *angles = mixed ? mixed->peers.attitude[i] : attitudes[i];
    memcpy(s.wingAttitude[i], angles, sizeof(s.wingAttitude[i]));
    s.wingRollRate[i] = mixed ? mixed->peers.rollRate[i] : rates[i];
  }
}
} // namespace

#if !COFLY_BUILD_HIL
void sampleFlightServices(const ControlSample &mixed) {
  static uint32_t lastRevision = 0;
  latchAuxiliarySensors();
  {
    TaskCriticalSection guard;
    latchInteraircraftInputs();
    // 无新输出时保持命令，刷新当前测量。新输出只配对它实际使用的测量。
    captureFlightServices(latestSample, mixed.revision != lastRevision ? &mixed : nullptr);
    lastRevision = mixed.revision;
  }
  // Logger 是唯一写者。队列按值复制，SD 暂停时仍为数传和诊断更新快照。
  if (!logFileOpen || sdFileSessionActive() || deviceRebootPending()) return;
  if (xQueueSend(logQueue, &latestSample, 0) == pdTRUE)
    xSemaphoreGive(storageWakeSignal);
  else
    ++drops;
}
#endif

uint32_t droppedFlightLogSamples() { return drops.load(); }
uint32_t flightLogWriteFailures() { return writeFailures.load(); }

void initializeStorage() {
#if !COFLY_BUILD_HIL
  logQueue = xQueueCreateStatic(logDepth, sizeof(FlightServiceSample), logBuffer, &logQueueState);
  configASSERT(logQueue);
#endif
  requestQueue = xQueueCreateStatic(1, sizeof(StorageRequest *), requestBuffer, &requestQueueState);
  storageWakeSignal = xSemaphoreCreateBinaryStatic(&wakeState);
  configASSERT(requestQueue && storageWakeSignal);
}

void wakeStorage() {
  if (storageWakeSignal) xSemaphoreGive(storageWakeSignal);
}

bool runStorageOperation(StorageOperation operation, void *context) {
  // A nested operation such as OPEN -> flushLogger must not wait on itself.
  if (xTaskGetCurrentTaskHandle() == storageTask.load()) return operation(context);
  StaticSemaphore_t completion;
  StorageRequest request{operation, context, false, xSemaphoreCreateBinaryStatic(&completion)};
  StorageRequest *pointer = &request;
  if (xQueueSend(requestQueue, &pointer, portMAX_DELAY) != pdPASS) return false;
  wakeStorage();
  xSemaphoreTake(request.done, portMAX_DELAY);
  return request.result;
}

namespace {
void writeSample(const FlightServiceSample &sample) {
  if (!logFileOpen || !writeLoggerHeader(sample)) return;
  buildLoggerRecord(sample, false);
  if (!appendCsvLine()) return;
  if (millis() - fileCycle > 2000) {
    syncLog();
    fileCycle = millis();
  }
}
}

void serviceStorage() {
  storageTask.store(xTaskGetCurrentTaskHandle());
  uint32_t wait = ParameterStore::nextDelayMs();
#if !COFLY_BUILD_HIL
  const uint32_t fileWait = sdIdleDelayMs();
  if (fileWait < wait) wait = fileWait;
#if COFLY_RTOS_TRACE
  if (RtosTrace::active() && wait > 20) wait = 20;
#endif
#endif
  // A binary semaphore coalesces log samples, edits and explicit requests.
  // Deadlines cover dirty media, open file sessions and opt-in trace draining.
  xSemaphoreTake(storageWakeSignal, wait == UINT32_MAX ? portMAX_DELAY : pdMS_TO_TICKS(wait));
  StorageRequest *request;
  if (xQueueReceive(requestQueue, &request, 0) == pdTRUE) {
    request->result = request->operation(request->context);
    xSemaphoreGive(request->done);
  }
#if !COFLY_BUILD_HIL
  serviceStorageFiles();
#endif
  ParameterStore::service();
#if !COFLY_BUILD_HIL
  FlightServiceSample sample;
  if (xQueueReceive(logQueue, &sample, 0) == pdTRUE) writeSample(sample);
#if COFLY_RTOS_TRACE
  RtosTrace::service();
#endif
  if (uxQueueMessagesWaiting(logQueue)) wakeStorage();
#endif
}

#if COFLY_BUILD_HIL
// [HIL OBS 2026-10-28 v1.0] 只复用实飞CSV序列化，不初始化传感器、不改控制状态、不访问SD。
// 返回不含换行的字节数；缓冲不足返回0。HIL专用模块负责快照元数据与逻辑50Hz采样。
size_t formatHilFlightLog(bool header, char *buffer, size_t capacity) {
  if (!header) {
    latchInteraircraftInputs();
    captureFlightServices(latestSample, &hilMixedInput());
  }
  buildLoggerRecord(latestSample, header);
  const size_t length = dataString.length();
  if (length + 1 > capacity) return 0;
  memcpy(buffer, dataString.c_str(), length + 1);
  return length;
}
#endif
