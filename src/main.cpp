#include "config/hil_config.h"
#include "config/aircraft_config.h"
#include "config/flight_config.h"
#include "config/serial_config.h"
#include "system/flight_lock.h"
// 飞控入口：仅编排初始化与每周期任务；各模块的状态和实现留在对应模块中。

#include "actuators/actuator_output.h"
#include "control/control_modes.h"
#include "control/control_pipeline.h"
#include "sensors/imu_sampling.h"
#include "sensors/filters.h"
#include "diagnostics/firmware_debug.h"
#include "diagnostics/debug_print.h"
#include "system/flight_clock.h"
#include "interface/human_interface.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include "logging/logger.h"
#include "logging/flight_storage.h"
#include "diagnostics/rtos_trace.h"
#include "parameters/parameter_service.h"
#include "parameters/control_parameters.h"
#include "radio_comm/radio_comm.h"
#include "parameters/radio_tuning.h"
#include "sensors/sensor_processing.h"
#include "sensors/sensor_calibration.h"
#include "telemetry/telemetry.h"
#include <Arduino.h>

#include "system/rtos_sync.h"
#include "system/device_reboot.h"
#include "system/flight_tasks.h"
#include "system/frame_rx.h"
#include "system/uart_rx.h"
#include <queue.h>
#include <semphr.h>
#if COFLY_BUILD_HIL
#include <event_groups.h>
#include "hil/hil_entry.h"
#include "hil/hil_runtime.h"
#endif

namespace {
constexpr TickType_t loggerPeriod = pdMS_TO_TICKS(20);
constexpr TickType_t imuPeriod = pdMS_TO_TICKS(2);
static_assert(configTICK_RATE_HZ == 1000, "CoFly requires a 1 kHz tick");
constexpr UBaseType_t radioPriority = 4;
constexpr UBaseType_t airspeedPriority = 7, flightPriority = 8;
constexpr UBaseType_t startupPriority = flightPriority + 1;
static_assert(configMAX_PRIORITIES > startupPriority, "Startup must outrank all flight tasks");
static_assert(configUSE_PREEMPTION == 1 && configUSE_TASK_NOTIFICATIONS == 1, "Data-driven tasks");
static_assert(configTICK_RATE_HZ == imuPeriod * 500, "Reconfigure INDI filters for other IMU periods");

// Depths in StackType_t words. Only the IMU task needs a full FIFO batch.
DMAMEM StackType_t mixerStack[2048], linksStack[1536];
DMAMEM StackType_t imuStack[2048], stabilizeStack[2048], manualStack[1024];
DMAMEM StackType_t airspeedStack[768];
DMAMEM StackType_t radioStack[1024], flightModeManagerStack[1024];
StaticTask_t radioTcb, flightModeManagerTcb;
TaskHandle_t radioHandle, flightModeManagerHandle;
DMAMEM StackType_t storageStack[4096];
StaticTask_t storageTcb;
TaskHandle_t storageHandle;
StaticTask_t hmiTcb;
TaskHandle_t hmiHandle;
#if COFLY_BUILD_HIL
DMAMEM StackType_t hmiStack[512];
DMAMEM StackType_t sessionStack[6144];
StaticTask_t sessionTcb;
StaticEventGroup_t doneStorage;
EventGroupHandle_t done;
constexpr EventBits_t ioDone = 1u << 5, workFailed = 1u << 6;
#else
constexpr UBaseType_t sensorPriority = 3;
constexpr TickType_t airSensorPeriod = pdMS_TO_TICKS(AirspeedSamplePeriodUs / 1000u);
static_assert(airSensorPeriod * 1000u == AirspeedSamplePeriodUs, "Air sensor period must be whole ticks");
DMAMEM StackType_t parameterStack[3072], loggerStack[1024], telemetryStack[2048];
StaticTask_t loggerTcb, parameterTcb, telemetryTcb;
TaskHandle_t loggerHandle, parameterHandle, telemetryHandle;
DMAMEM StackType_t airSensorStack[1024], rotateStack[768], strainStack[768], hmiStack[1536];
StaticTask_t airSensorTcb, rotateTcb, strainTcb;
TaskHandle_t airSensorHandle, rotateHandle, strainHandle, barometerHandle;
#if defined(USE_BAROMETER)
DMAMEM StackType_t barometerStack[1024];
StaticTask_t barometerTcb;
#endif
StaticSemaphore_t wire1MutexStorage, wire2MutexStorage;
SemaphoreHandle_t wire1Mutex, wire2Mutex;
// Mixer 在两次等待之间不阻塞。低优先级 Logger 和 HMI 在临界区读取已输出的这一拍。
ControlSample mixedInput;
#endif
StaticTask_t mixerTcb, linksTcb;
StaticTask_t imuTcb, stabilizeTcb, manualTcb, airspeedTcb;
TaskHandle_t mixerHandle, linksHandle;
TaskHandle_t imuHandle, stabilizeHandle, manualHandle, airspeedHandle;

StaticQueue_t airControl;
DMAMEM uint8_t airStorage[sizeof(AirspeedSample)];
QueueHandle_t airQueue;
ImuPipelineStats stats{};

void notifyControllers(uint32_t work) {
  if (work & ControlWork::Stabilize) xTaskNotifyGive(stabilizeHandle);
  if (work & ControlWork::Manual) xTaskNotifyGive(manualHandle);
}

#if COFLY_BUILD_HIL
// The session dispatches IO. The IMU releases control tasks. Acknowledgements are produced
// after all writes by that worker. No worker advances on a wall-clock tick.
void completeWork(EventBits_t bit, bool ok) {
  xEventGroupSetBits(done, bit | (ok ? 0 : workFailed));
}
bool waitForWork(EventBits_t mask) {
  const auto observed = xEventGroupWaitBits(done, mask, pdTRUE, pdTRUE, portMAX_DELAY);
  if (observed & workFailed) xEventGroupClearBits(done, workFailed);
  return (observed & (mask | workFailed)) == mask;
}

void runSession(void *) {
  initializeHilSession();
  for (;;) {
    if (!pollHilSession()) vTaskDelay(1); // Let idle run between sessions.
    yield(); // Arduino background services, including Ethernet and USB.
  }
}

// HIL 只显示仿真模式，不采集实体按键，也不启动周期刷新。
void hmiTask(void *) {
  initializeFlightModeIndicators();
  for (;;) {
    uint32_t mode;
    if (xTaskNotifyWait(0, UINT32_MAX, &mode, portMAX_DELAY) == pdTRUE)
      displayFlightModeIndicators(static_cast<FlightMode>(mode));
  }
}

void waitForSimulationJobs() {
  for (;;) {
    uint32_t job;
    if (xTaskNotifyWait(0, UINT32_MAX, &job, portMAX_DELAY) == pdTRUE)
      completeWork(ioDone, Hil::execute(static_cast<Hil::Job>(job)));
  }
}
void imuTask(void *) { waitForSimulationJobs(); }
void radioTask(void *) { waitForSimulationJobs(); }
void flightModeManagerTask(void *) { waitForSimulationJobs(); }
void mixerTask(void *) { waitForSimulationJobs(); }
void linkTask(void *) { waitForSimulationJobs(); }
#else
constexpr uint32_t mixReady = 1u, lockRequested = 2u;

bool controlEnabled() {
  return aircraftConfigurationValid() && !parameterRebootRequired() && !deviceRebootPending();
}

// Skip elapsed releases instead of running missed iterations back to back.
TickType_t skipElapsedReleases(TickType_t &release, TickType_t period) {
  const TickType_t missed = (xTaskGetTickCount() - release) / period;
  release += missed * period;
  return missed;
}

void imuTask(void *) {
  TickType_t release = xTaskGetTickCount();
  Imu::RawBatch batch{};
  Imu::startSampling();
  for (;;) {
    bool ready = false;
    const auto result = Imu::readBatch(batch);
    if (result == Imu::ReadResult::Ready) {
      stats.gyroSamples += batch.gyroCount;
      stats.accelSamples += batch.accelCount;
      Imu::filterBatch(batch);
      ready = batch.gyroCount != 0;
    } else if (result == Imu::ReadResult::Reset) {
      ++stats.fifoResets;
    }
    if (ready && controlEnabled()) {
      const uint32_t work = publishImuWork(batch.readCycles, batch.sampleUs);
      stats.sampleUs = batch.sampleUs;
      stats.publishUs = micros();
      ++stats.publications;
      if (publishLocalImuState()) xTaskNotifyGive(linksHandle);
      notifyControllers(work);
    }
    pollImuCalibration();
    stats.imuMissed += skipElapsedReleases(release, imuPeriod);
    xTaskDelayUntil(&release, imuPeriod);
  }
}

void mixerTask(void *) {
  uint32_t lastRevision = 0;
  for (;;) {
    uint32_t reasons;
    if (xTaskNotifyWait(0, UINT32_MAX, &reasons, portMAX_DELAY) != pdTRUE) continue;
    FrameRx::ControlWindow rxWindow;
    const bool mix = (reasons & mixReady) != 0;
    const uint32_t start = ARM_DWT_CYCCNT;
    const bool enabled = controlEnabled();
    // 有新结果时由正常输出路径执行锁定配平。重复通知本身不触发写入。
    if (!mix || !mixAndMapControls(mixedInput, enabled, &lastRevision)) {
      if (((reasons & lockRequested) && isFlightLocked()) || (mix && !enabled)) {
        commandSafeActuatorPositions();
        acknowledgeCalibrationLock();
      }
      continue;
    }
    const uint32_t missed = mixedInput.revision - lastRevision - 1u;
    lastRevision = mixedInput.revision;
    updateFlightClock();
    applyActuatorCommands();
    const uint32_t cyclesPerUs = F_CPU_ACTUAL / 1000000u;
    const uint32_t imuToPwm = isStabilizedMode(mixedInput.intent.mode)
        ? (ARM_DWT_CYCCNT - mixedInput.readCycles) / cyclesPerUs : 0u;
    acknowledgeCalibrationLock();
    if (aircraftId() == 1 && !aircraftIsSingle() && publishChildCommands(mixedInput.revision))
      xTaskNotifyGive(linksHandle);
    finishFlightCycle(imuToPwm, (ARM_DWT_CYCCNT - start) / cyclesPerUs, missed);
  }
}

void linkTask(void *) {
  AircraftPeerState peers;
  for (;;) {
    const uint8_t sides = pollFlightLinks(peers);
    if (sides) publishPeerSamples(sides, peers);
    // Only a blocked transmission needs a retry deadline. RX never polls.
    ulTaskNotifyTake(pdTRUE, flightLinkWritePending() ? pdMS_TO_TICKS(1) : portMAX_DELAY);
  }
}

void radioTask(void *) {
  for (;;) {
    pollRadioInput();
    latchRadioInput();
    notifyFlightModeManager();
#if defined(USE_SBUS_RX)
    // One timeout invalidates the tuning input. Keep the last stick values.
    const auto expiry = radioExpiryDelayMs();
    ulTaskNotifyTake(pdTRUE, expiry == UINT32_MAX ? portMAX_DELAY : pdMS_TO_TICKS(expiry));
#else
    // Optional PWM/PPM GPIO receivers do not use the serial framing driver.
    vTaskDelay(pdMS_TO_TICKS(4));
#endif
  }
}

// Radio 发布通道，Parameters 提交映射或目标参数。通知可合并，待消费的新帧保存在接收快照中。
void flightModeManagerTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint32_t work;
    {
      TaskCriticalSection guard;
      if (!controlEnabled() || requestRadioTuning()) continue;
      work = updateFlightModeManager(takeNewRadioInput());
    }
    notifyControllers(work);
  }
}

// Wire1 由转角和 OLED 共用，Wire2 由空速和气压计共用。等待总线时允许抢占。
class BusLock {
public:
  explicit BusLock(SemaphoreHandle_t mutex) : mutex_(mutex) {
    while (xSemaphoreTake(mutex_, portMAX_DELAY) != pdTRUE) {}
  }
  ~BusLock() { xSemaphoreGive(mutex_); }
  BusLock(const BusLock &) = delete;
  BusLock &operator=(const BusLock &) = delete;
private:
  SemaphoreHandle_t mutex_;
};

void waitForPeriod(TickType_t &release, TickType_t period) {
  skipElapsedReleases(release, period);
  xTaskDelayUntil(&release, period);
}

void airSensorTask(void *startup) {
  // 开机校零时独占 Wire2。等启动任务建好空速队列及所有控制任务再进入周期采样。
  calibrateAirspeedSensor();
  xTaskNotifyGive(static_cast<TaskHandle_t>(startup));
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

  AirspeedSchedule schedule;
  AirspeedFilter filter;
  const TickType_t start = xTaskGetTickCount();
  TickType_t release = start;
  for (;;) {
    // 调度按 RTOS 周期推进，低通和 PI 各自使用传感器的实测时间差。
    const bool publish = schedule.poll((release - start) * 1000u) == AirspeedSchedule::Action::Publish;
    AirspeedReading raw{};
    {
      BusLock lock(wire2Mutex);
      if (airspeedCalibrationActive()) {
        if (publish) pollAirspeedCalibration(); // 校零仍按 50 Hz 读取压力。
        raw.timeUs = micros();
      } else {
        raw = readAirspeedSensor();
        ++stats.airspeedReads;
      }
    }
    if (aircraftId() == 1) {
      filter.update(raw, micros(), ControlParameters::airspeed_lpf_hz);
      if (publish) {
        const auto air = filter.publish(); // 无效结果也唤醒控制任务。
        xQueueOverwrite(airQueue, &air);
      }
    }
    waitForPeriod(release, airSensorPeriod);
  }
}

void rotateTask(void *) {
  TickType_t release = xTaskGetTickCount();
  for (;;) {
    {
      BusLock lock(wire1Mutex);
      getRotateSensor1();
    }
    pollRotateCalibration();
    waitForPeriod(release, pdMS_TO_TICKS(2));
  }
}

void strainTask(void *) {
  TickType_t release = xTaskGetTickCount();
  for (;;) {
    Strain_read_all(); // 10 Hz 发请求，每 2 ms 处理已到达的应答字节。
    waitForPeriod(release, pdMS_TO_TICKS(2));
  }
}

#if defined(USE_BAROMETER)
void barometerTask(void *) {
  TickType_t release = xTaskGetTickCount();
  for (;;) {
    {
      BusLock lock(wire2Mutex);
      getbarodata();
    }
    waitForPeriod(release, pdMS_TO_TICKS(500));
  }
}
#endif

// 模式灯不依赖 OLED 初始化结果、刷新频率或 Wire1 总线锁。
void hmiTask(void *) {
  initializeFlightModeIndicators();
  TickType_t release = xTaskGetTickCount();
  for (;;) {
    ProcessButtonState();
    if (aircraftConfigurationValid()) {
      FlightMode mode;
      {
        TaskCriticalSection guard;
        mode = mixedInput.intent.mode;
      }
      displayFlightModeIndicators(mode);
    }
    {
      BusLock lock(wire1Mutex);
      serviceDisplayTransfer();
    }
    displayAttitude();
    waitForPeriod(release, pdMS_TO_TICKS(2));
  }
}

void loggerTask(void *) {
  TickType_t release = xTaskGetTickCount();
  for (;;) {
    sampleFlightServices(mixedInput);
    waitForPeriod(release, loggerPeriod);
  }
}

void parameterTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    serviceRadioTuning(controlEnabled());
    serviceCalibrationParameters();
    pollParameterService();
    RadioTuning::publishStatus();
  }
}

void telemetryTask(void *) {
  uint32_t debugDue = millis();
  for (;;) {
    const bool debug = debugPrintsEnabled();
    if (debug && int32_t(millis() - debugDue) >= 0) {
      runDebugPrints();
      debugDue = millis() + 100;
    }
    telemetry();
    const uint32_t now = millis();
    const int32_t debugWait = debug ? int32_t(debugDue - now) : INT32_MAX;
    const auto wait = telemetryDelayMs(now);
    if (debugWait > 0 && wait)
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait < uint32_t(debugWait) ? wait : uint32_t(debugWait)));
  }
}

#endif

// Both mode tasks remain resident. Only a complete result can release Mixer.
template<uint32_t job>
void controllerTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#if !COFLY_BUILD_HIL
    FrameRx::ControlWindow rxWindow;
#endif
    bool ok;
    if constexpr (job == ControlWork::Manual) {
      ok = processManual();
      if (ok) ++stats.manualUpdates;
    } else {
      bool rollReady = false;
      ok = processStabilize(&rollReady);
      if (ok) {
        ++stats.stabilizeUpdates;
        if (rollReady) ++stats.rollUpdates;
      }
    }
#if COFLY_BUILD_HIL
    completeWork(job, ok);
#else
    if (ok) xTaskNotify(mixerHandle, mixReady, eSetBits);
#endif
  }
}

void airspeedTask(void *) {
  AirspeedSample sample;
  for (;;) {
    if (xQueueReceive(airQueue, &sample, portMAX_DELAY) != pdPASS) continue;
#if !COFLY_BUILD_HIL
    if (!controlEnabled()) continue;
    FrameRx::ControlWindow rxWindow;
#endif
    const bool ok = processAirspeed(sample);
    if (ok) ++stats.airspeedUpdates;
#if COFLY_BUILD_HIL
    completeWork(ControlWork::Airspeed, ok);
#endif
  }
}

void storageTask(void *) {
  for (;;) serviceStorage();
}

void startupTask(void *) {
  initializeStorage();
  storageHandle = xTaskCreateStatic(storageTask, "Storage",
      4096, nullptr, 1, storageStack, &storageTcb);
  if (!storageHandle) {
    configASSERT(false);
    for (;;) {}
  }
#if !COFLY_BUILD_HIL
  // 建立串口链路，再初始化传感器、执行器和控制器。
  initializeFirmwareDebug();
  beginTelemetryLink();
  beginInteraircraftLinks();
  beginStrainSensorLink();

  initializeHumanInterface();
  // Wait for the same storage owner used in flight, including boot migrations.
  runStorageOperation([](void *) {
    initializeLogger();
#if COFLY_RTOS_TRACE
    RtosTrace::open(loggerSdReady(), loggerFileNumber());
#endif
    initializeParameterService(loggerSdReady());
    return true;
  }, nullptr);
  displayfilenum();
  RadioTuning::publishStatus();
  while (!attachActuators()) delay(1000); // Retry only on FlexPWM initialization failure.
  initializeCommandLinks();
  initializeSensorLinks();
  initializeAirDataBus();
  initializeRotateSensor();
  loadImuCalibration();
  displayAircraftIdentity();
  if (aircraftId() == 1) radioSetup();
  commandSafeActuatorPositions();
  if (!UartRx::begin(aircraftId() == 1)) {
    USBSerial.println("UART RX DMA allocation failed; outputs remain locked");
    for (;;) delay(1000);
  }
  while (!Imu::initialize()) {
    USBSerial.println("IMU initialization failed, retrying");
    delay(1000);
  }
  USBSerial.printf("%s initialized\n", Imu::name);
  wire1Mutex = xSemaphoreCreateMutexStatic(&wire1MutexStorage);
  wire2Mutex = xSemaphoreCreateMutexStatic(&wire2MutexStorage);
  airSensorHandle = xTaskCreateStatic(airSensorTask, "AirSensor",
      1024, xTaskGetCurrentTaskHandle(), sensorPriority, airSensorStack, &airSensorTcb);
  if (!wire1Mutex || !wire2Mutex || !airSensorHandle) {
    configASSERT(false);
    for (;;) {}
  }
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  initializeInitialAttitude();
  resetControlPipeline();
  // 第一帧混控前也能读取初始模式。保留 revision=0，不产生控制或日志事件。
  if (aircraftConfigurationValid()) mixedInput.intent.mode = readControlIntent({}).mode;
  // The Radio task drains startup DMA events. Until then keep the initialized targets.
  if (aircraftId() == 1) updateFlightModeManager(false);
  initializeControlFilters();
  latchAuxiliarySensors();
#endif

  // Startup outranks every worker until it deletes itself. Keep scheduling enabled.
  airQueue = xQueueCreateStatic(1, sizeof(AirspeedSample), airStorage, &airControl);
  hmiHandle = xTaskCreateStatic(hmiTask, "HMI",
      sizeof(hmiStack) / sizeof(hmiStack[0]), nullptr, 3, hmiStack, &hmiTcb);
#if COFLY_BUILD_HIL
  done = xEventGroupCreateStatic(&doneStorage);
  const TaskHandle_t session = xTaskCreateStatic(runSession, "HIL", 6144, nullptr, 3, sessionStack, &sessionTcb);
  const bool servicesReady = session && done;
#else
  parameterHandle = xTaskCreateStatic(parameterTask, "Parameters",
      3072, nullptr, 2, parameterStack, &parameterTcb);
  telemetryHandle = xTaskCreateStatic(telemetryTask, "Telemetry",
      2048, nullptr, 2, telemetryStack, &telemetryTcb);
  rotateHandle = xTaskCreateStatic(rotateTask, "Rotate",
      768, nullptr, sensorPriority, rotateStack, &rotateTcb);
  strainHandle = xTaskCreateStatic(strainTask, "Strain",
      768, nullptr, sensorPriority, strainStack, &strainTcb);
#if defined(USE_BAROMETER)
  if (barometerAvailable())
    barometerHandle = xTaskCreateStatic(barometerTask, "Barometer",
        1024, nullptr, sensorPriority, barometerStack, &barometerTcb);
#endif
  loggerHandle = xTaskCreateStatic(loggerTask, "Logger",
      1024, nullptr, 3, loggerStack, &loggerTcb);
  const bool servicesReady = parameterHandle && telemetryHandle && loggerHandle &&
      rotateHandle && strainHandle && (!barometerAvailable() || barometerHandle);
#endif
  // HIL selects the board role at session start, after the workers are created.
  const bool needsRadio = COFLY_BUILD_HIL || aircraftId() == 1;
  if (needsRadio) {
    radioHandle = xTaskCreateStatic(radioTask, "Radio",
        1024, nullptr, radioPriority, radioStack, &radioTcb);
    // 内核任务名最多 9 个可见字符，追踪查看器显示为 Flight Mode Manager。
    flightModeManagerHandle = xTaskCreateStatic(flightModeManagerTask, "FlightMgr",
        1024, nullptr, radioPriority, flightModeManagerStack, &flightModeManagerTcb);
  }
  linksHandle = xTaskCreateStatic(linkTask, "Links",
      1536, nullptr, flightPriority, linksStack, &linksTcb);
  imuHandle = xTaskCreateStatic(imuTask, "IMU",
      2048, nullptr, flightPriority, imuStack, &imuTcb);
  stabilizeHandle = xTaskCreateStatic(controllerTask<ControlWork::Stabilize>, "Stabilize",
      2048, nullptr, flightPriority, stabilizeStack, &stabilizeTcb);
  manualHandle = xTaskCreateStatic(controllerTask<ControlWork::Manual>, "Manual",
      1024, nullptr, flightPriority, manualStack, &manualTcb);
  airspeedHandle = xTaskCreateStatic(airspeedTask, "Airspeed",
      768, nullptr, airspeedPriority, airspeedStack, &airspeedTcb);
  mixerHandle = xTaskCreateStatic(mixerTask, "Mixer",
      2048, nullptr, flightPriority, mixerStack, &mixerTcb);
  if (!servicesReady || !hmiHandle || (needsRadio && (!radioHandle || !flightModeManagerHandle)) ||
      !linksHandle || !airQueue ||
      !imuHandle || !stabilizeHandle || !manualHandle ||
      !airspeedHandle || !mixerHandle) {
    configASSERT(false);
    for (;;) {} // Keep the locked outputs and never release a partial set of workers.
  }
#if !COFLY_BUILD_HIL
  // Each worker drains pre-start frames once before waiting for notifications.
  FrameRx::enableNotifications();
  xTaskNotifyGive(airSensorHandle);
#endif
  vTaskDelete(nullptr); // The idle task reclaims the one-shot startup stack.
}
} // namespace

#if COFLY_BUILD_HIL
bool Hil::dispatch(Hil::Job job) {
  TaskHandle_t worker = linksHandle;
  if (job == Job::Prepare || job == Job::Publish) worker = imuHandle;
  if (job == Job::Radio) worker = radioHandle;
  if (job == Job::FlightModeManager) worker = flightModeManagerHandle;
  if (job == Job::Mix) worker = mixerHandle;
  if (xTaskNotify(worker, static_cast<uint32_t>(job), eSetValueWithoutOverwrite) != pdPASS)
    return false;
  if (!waitForWork(ioDone)) return false;
  // 会话任务在混控完成后只转交最新模式，仿真步无需等待 HMI。
  if (job == Job::Mix) {
    static int lastMode = -1;
    if (currentFlightMode != lastMode) {
      lastMode = currentFlightMode;
      xTaskNotify(hmiHandle, static_cast<uint32_t>(currentFlightMode), eSetValueWithOverwrite);
    }
  }
  return true;
}

bool Hil::dispatchControllers(uint32_t work, const AirspeedSample *air) {
  if (air && xQueueOverwrite(airQueue, air) != pdPASS) return false;
  notifyControllers(work);
  return waitForWork(work);
}
#else
static TaskHandle_t receiveTask(FrameRx::Source source) {
  using FrameRx::Source;
  return source == Source::Radio ? radioHandle :
      (source == Source::Left || source == Source::Right) ? linksHandle : telemetryHandle;
}

void FrameRx::notifyAfterControl(Source source) {
  if (auto task = receiveTask(source)) xTaskNotifyGive(task);
}

void FrameRx::notifyFromISR(Source source) {
  // USB IRQ can run above the RTOS ceiling. Pend the shared Telemetry
  // worker's UART IRQ to issue the notification at an RTOS-safe priority.
  if (source == Source::Usb) {
    UartRx::pendUsbWake();
    return;
  }
  const auto task = receiveTask(source);
  if (!task) return;
  BaseType_t higher = pdFALSE;
  vTaskNotifyGiveFromISR(task, &higher);
  portYIELD_FROM_ISR(higher);
}

void notifyFlightModeManager() {
  if (flightModeManagerHandle) xTaskNotifyGive(flightModeManagerHandle);
}
void notifyTelemetryTask() {
  if (telemetryHandle && xTaskGetCurrentTaskHandle() != telemetryHandle) xTaskNotifyGive(telemetryHandle);
}
void notifyParameterTask() {
  if (parameterHandle) xTaskNotifyGive(parameterHandle);
}

void requestLockedOutput() {
  if (mixerHandle) xTaskNotify(mixerHandle, lockRequested, eSetBits);
}

FlightStackMargins flightStackMargins() {
  return {
    uxTaskGetStackHighWaterMark(storageHandle),
    uxTaskGetStackHighWaterMark(parameterHandle),
    uxTaskGetStackHighWaterMark(airSensorHandle),
    uxTaskGetStackHighWaterMark(rotateHandle),
    uxTaskGetStackHighWaterMark(strainHandle),
    barometerHandle ? uxTaskGetStackHighWaterMark(barometerHandle) : 0u,
    uxTaskGetStackHighWaterMark(hmiHandle),
    uxTaskGetStackHighWaterMark(linksHandle),
    uxTaskGetStackHighWaterMark(imuHandle),
    uxTaskGetStackHighWaterMark(stabilizeHandle),
    uxTaskGetStackHighWaterMark(manualHandle),
    uxTaskGetStackHighWaterMark(airspeedHandle),
    uxTaskGetStackHighWaterMark(mixerHandle),
    radioHandle ? uxTaskGetStackHighWaterMark(radioHandle) : 0u,
    flightModeManagerHandle ? uxTaskGetStackHighWaterMark(flightModeManagerHandle) : 0u,
    uxTaskGetStackHighWaterMark(telemetryHandle),
    uxTaskGetStackHighWaterMark(loggerHandle)
  };
}

#endif

ImuPipelineStats imuPipelineStats() {
  TaskCriticalSection guard;
  return stats;
}

void setup() {
  const BaseType_t created = xTaskCreate(startupTask, "Startup", 3072, nullptr, startupPriority, nullptr);
  configASSERT(created == pdPASS);
  if (created == pdPASS) vTaskStartScheduler();
  for (;;) {} // Stay here if startup task creation or scheduler startup fails.
}

void loop() {}
