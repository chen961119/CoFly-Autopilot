#include "tasks/scheduler.h"
#include "tasks/shared_state.h"
#include "tasks/flight_tasks.h"
#include "config/flight_config.h"
#include "config/aircraft_config.h"
#include "flight_mode_manager/control_modes.h"
#include "control/control_pipeline.h"
#include "control/control_snapshots.h"
#include "hmi/human_interface.h"
#include "links/interaircraft_comm.h"
#include "tasks/storage_queue.h"
#include "logger/logger.h"
#include "logger/flight_service_sample.h"
#include "imu/imu_sampling.h"
#include "sensors/sensor_processing.h"
#include "radio/radio_comm.h"
#include "system/frame_rx.h"
#include "system/uart_rx.h"
#include <Arduino.h>
#include <atomic>
#include <FreeRTOS.h>
#include <task.h>
#include <queue.h>
#include <semphr.h>

#ifndef COFLY_FREERTOS_CONFIG_LOADED
#error "Include src/tasks for the kernel and application so trace hooks are installed"
#endif

#if COFLY_BUILD_HIL
#include <event_groups.h>
#include "hil/hil_entry.h"
#include "hil/hil_runtime.h"
#else
#include "system/flight_enabled.h"
#include "air_sensor/airspeed_sampling.h"
#endif

// 调度入口。查看创建顺序请从 startupTask() 开始，查看唤醒条件请找对应的 xxxTask()。
// 任务函数只负责等待、调用单轮业务和通知下一步。算法和驱动位于 src 下各功能目录。
SharedStateGuard::SharedStateGuard() { taskENTER_CRITICAL(); }
SharedStateGuard::~SharedStateGuard() { taskEXIT_CRITICAL(); }

namespace {
constexpr TickType_t imuSensorPeriod = pdMS_TO_TICKS(2);
static_assert(configTICK_RATE_HZ == 1000, "CoFly requires a 1 kHz tick");
constexpr UBaseType_t radioPriority = 4;
constexpr UBaseType_t airspeedBasedControlPriority = 7, flightPriority = 8;
constexpr UBaseType_t startupPriority = flightPriority + 1;
static_assert(configMAX_PRIORITIES > startupPriority, "Startup must outrank all flight tasks");
static_assert(configUSE_PREEMPTION == 1 && configUSE_TASK_NOTIFICATIONS == 1, "Data-driven tasks");
static_assert(configTICK_RATE_HZ == imuSensorPeriod * 500, "Reconfigure INDI filters for other IMU periods");

// 实飞与 HIL 共用的工作线程。只有栈放在 DMAMEM，深度以 StackType_t 为单位。
DMAMEM StackType_t mixerStack[2048], linksStack[1536];
DMAMEM StackType_t imuSensorStack[2048], imuBasedControlStack[2048];
DMAMEM StackType_t airspeedBasedControlStack[768];
DMAMEM StackType_t radioStack[1024], flightModeManagerStack[1024];
DMAMEM StackType_t storageStack[4096];
StaticTask_t mixerTcb, linksTcb, imuSensorTcb, imuBasedControlTcb, airspeedBasedControlTcb;
StaticTask_t radioTcb, flightModeManagerTcb, storageTcb, hmiTcb;
TaskHandle_t mixerHandle, linksHandle, imuSensorHandle, imuBasedControlHandle, airspeedBasedControlHandle;
TaskHandle_t radioHandle, flightModeManagerHandle, storageHandle, hmiHandle;

#if COFLY_BUILD_HIL
DMAMEM StackType_t hmiStack[512];
DMAMEM StackType_t sessionStack[6144];
StaticTask_t sessionTcb;
StaticEventGroup_t doneStorage;
EventGroupHandle_t done;
constexpr EventBits_t ioDone = 1u << 5, workFailed = 1u << 6;
#else
constexpr UBaseType_t sensorPriority = 3;
constexpr TickType_t loggerPeriod = pdMS_TO_TICKS(20);
constexpr TickType_t hmiPeriod = pdMS_TO_TICKS(2);
constexpr TickType_t rotatePeriod = pdMS_TO_TICKS(2);
constexpr TickType_t airspeedSensorPeriod = pdMS_TO_TICKS(AirspeedSamplePeriodUs / 1000u);
static_assert(airspeedSensorPeriod * 1000u == AirspeedSamplePeriodUs, "Air sensor period must be whole ticks");
DMAMEM StackType_t parameterStack[3072], loggerStack[1024], telemetryStack[2048];
StaticTask_t loggerTcb, parameterTcb, telemetryTcb;
TaskHandle_t loggerHandle, parameterHandle, telemetryHandle;
DMAMEM StackType_t airspeedSensorStack[1024], rotateStack[768], hmiStack[1536];
StaticTask_t airspeedSensorTcb, rotateTcb;
TaskHandle_t airspeedSensorHandle, rotateHandle;
#if USE_GPS_M8N
DMAMEM StackType_t gpsStack[768];
StaticTask_t gpsTcb;
TaskHandle_t gpsHandle;
#endif
StaticSemaphore_t wire1MutexStorage;
SemaphoreHandle_t wire1Mutex;
// Mixer 在两次等待之间不阻塞。低优先级 Logger 和 HMI 在临界区读取已输出的这一拍。
ControlSample mixedInput;
#endif

ImuPipelineStats stats{};

// 从实际数组推导栈深度，避免注册任务时重复填写字数。
template <size_t N, size_t NameSize>
TaskHandle_t startTask(TaskFunction_t run, const char (&name)[NameSize], UBaseType_t priority,
                       StackType_t (&stack)[N], StaticTask_t &tcb, void *argument = nullptr) {
  static_assert(NameSize <= configMAX_TASK_NAME_LEN, "FreeRTOS would truncate the task name");
  return xTaskCreateStatic(run, name, N, argument, priority, stack, &tcb);
}

void dispatchControl(uint32_t work) {
  if (work & ControlWork::Airspeed)
    xTaskNotify(airspeedBasedControlHandle, ControlWork::Airspeed, eSetValueWithOverwrite);
  const uint32_t mode = work & (ControlWork::Manual | ControlWork::Stabilize);
  if (mode) xTaskNotify(imuBasedControlHandle, mode, eSetValueWithOverwrite);
}

#if COFLY_BUILD_HIL
// HIL 由会话同步推进。每个线程完成本步所有写入后才确认完成。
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
void imuSensorTask(void *) { waitForSimulationJobs(); }
void radioTask(void *) { waitForSimulationJobs(); }
void flightModeManagerTask(void *) { waitForSimulationJobs(); }
void mixerTask(void *) { waitForSimulationJobs(); }
void linkTask(void *) { waitForSimulationJobs(); }
#else
// 实飞按周期或事件唤醒。Mixer 的两个原因可以合并到同一次通知中。
constexpr uint32_t mixReady = 1u, lockRequested = 2u;

static_assert(UartRx::irqPriority >= configMAX_SYSCALL_INTERRUPT_PRIORITY);

TickType_t skipElapsedReleases(TickType_t &release, TickType_t period) {
  const TickType_t missed = (xTaskGetTickCount() - release) / period;
  release += missed * period;
  return missed;
}

void waitForPeriod(TickType_t &release, TickType_t period) {
  skipElapsedReleases(release, period);
  xTaskDelayUntil(&release, period);
}

// 先执行，再按计划时刻休眠。跳过过时周期，避免一次超时后连续补跑。
void imuSensorTask(void *) {
  TickType_t release = xTaskGetTickCount();
  Imu::RawBatch batch{};
  Imu::startSampling();
  for (;;) {
    FlightTasks::imu(batch, stats);
    stats.imuMissed += skipElapsedReleases(release, imuSensorPeriod);
    xTaskDelayUntil(&release, imuSensorPeriod);
  }
}

void mixerTask(void *) {
  uint32_t lastRevision = 0;
  for (;;) {
    uint32_t reasons;
    if (xTaskNotifyWait(0, UINT32_MAX, &reasons, portMAX_DELAY) != pdTRUE) continue;
    FrameRx::ControlWindow rxWindow;
    FlightTasks::mixer(mixedInput, lastRevision, reasons & mixReady, reasons & lockRequested);
  }
}

// Links 和 Radio 启动时先处理积压的接收数据，再等下一次通知。
void linkTask(void *) {
  AircraftPeerState peers;
  for (;;) {
    FlightTasks::links(peers);
    ulTaskNotifyTake(pdTRUE, flightLinkWritePending() ? pdMS_TO_TICKS(1) : portMAX_DELAY);
  }
}

void radioTask(void *) {
  for (;;) {
    FlightTasks::radio();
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

#if USE_GPS_M8N
void gpsTask(void *) {
  for (;;) {
    const uint32_t wait = FlightTasks::gps();
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait));
  }
}
#endif

void flightModeManagerTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    FlightTasks::flightModeManager();
  }
}

void airspeedSensorTask(void *startup) {
  // 告知 Startup 已完成校零，等控制线程创建后才开始采样。
  calibrateAirspeedSensor();
  xTaskNotifyGive(static_cast<TaskHandle_t>(startup));
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

  AirSensorState sensor;
  const TickType_t start = xTaskGetTickCount();
  TickType_t release = start;
  for (;;) {
    FlightTasks::airSensor(sensor, (release - start) * 1000u, stats);
    waitForPeriod(release, airspeedSensorPeriod);
  }
}

void rotateTask(void *) {
  TickType_t release = xTaskGetTickCount();
  for (;;) {
    FlightTasks::rotate();
    waitForPeriod(release, rotatePeriod);
  }
}

void hmiTask(void *) {
  initializeFlightModeIndicators();
  TickType_t release = xTaskGetTickCount();
  for (;;) {
    FlightTasks::hmi(mixedInput);
    waitForPeriod(release, hmiPeriod);
  }
}

void loggerTask(void *) {
  TickType_t release = xTaskGetTickCount();
  for (;;) {
    FlightTasks::logger(mixedInput);
    waitForPeriod(release, loggerPeriod);
  }
}

void parameterTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    FlightTasks::parameters();
  }
}

void telemetryTask(void *) {
  uint32_t debugDue = millis();
  for (;;) {
    const uint32_t wait = FlightTasks::telemetry(debugDue);
    if (wait) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait));
  }
}
#endif

// ImuBasedControl 与 AirspeedBasedControl 的计算入口由实飞和 HIL 共用。只在成功发布后计数。
void imuBasedControlTask(void *) {
  for (;;) {
    uint32_t job;
    if (xTaskNotifyWait(0, UINT32_MAX, &job, portMAX_DELAY) != pdTRUE) continue;
#if !COFLY_BUILD_HIL
    FrameRx::ControlWindow rxWindow;
#endif
    const bool ok = FlightTasks::control(job);
    if (ok) {
      if (job == ControlWork::Manual) ++stats.manualUpdates;
      else ++stats.stabilizeUpdates;
    }
#if COFLY_BUILD_HIL
    completeWork(job, ok);
#else
    if (ok) xTaskNotify(mixerHandle, mixReady, eSetBits);
#endif
  }
}

void airspeedBasedControlTask(void *) {
  AirspeedSample sample;
  for (;;) {
    if (xTaskNotifyWait(0, UINT32_MAX, nullptr, portMAX_DELAY) != pdTRUE) continue;
    if (!ControlSnapshots::takeAirspeed(sample)) continue;
#if !COFLY_BUILD_HIL
    if (!controlEnabled()) continue;
    FrameRx::ControlWindow rxWindow;
#endif
    const bool ok = FlightTasks::airspeed(sample);
    if (ok) ++stats.airspeedUpdates;
#if COFLY_BUILD_HIL
    completeWork(ControlWork::Airspeed, ok);
#endif
  }
}

// Storage 独占介质。普通日志只入队，显式请求由发起者等待完成。
std::atomic<TaskHandle_t> storageOwner{nullptr};
struct StorageRequest {
  StorageOperation operation;
  void *context;
  bool result;
  SemaphoreHandle_t done;
};
StaticQueue_t logQueueState, requestQueueState;
alignas(FlightServiceSample) uint8_t logBuffer[logDepth * sizeof(FlightServiceSample)];
alignas(StorageRequest *) uint8_t requestBuffer[sizeof(StorageRequest *)];
QueueHandle_t logQueue, requestQueue;
StaticSemaphore_t wakeState;
SemaphoreHandle_t storageWakeSignal;

void initializeStorage() {
#if !COFLY_BUILD_HIL
  logQueue = xQueueCreateStatic(logDepth, sizeof(FlightServiceSample), logBuffer, &logQueueState);
  configASSERT(logQueue);
#endif
  requestQueue = xQueueCreateStatic(1, sizeof(StorageRequest *), requestBuffer, &requestQueueState);
  storageWakeSignal = xSemaphoreCreateBinaryStatic(&wakeState);
  configASSERT(requestQueue && storageWakeSignal);
}

void storageTask(void *) {
  storageOwner.store(xTaskGetCurrentTaskHandle());
  for (;;) {
    const uint32_t wait = storageDelayMs();
    xSemaphoreTake(storageWakeSignal, wait == UINT32_MAX ? portMAX_DELAY : pdMS_TO_TICKS(wait));
    StorageRequest *request;
    if (xQueueReceive(requestQueue, &request, 0) == pdTRUE) {
      request->result = request->operation(request->context);
      xSemaphoreGive(request->done);
    }
    FlightTasks::storage();
#if !COFLY_BUILD_HIL
    if (uxQueueMessagesWaiting(logQueue)) wakeStorage();
#endif
  }
}

// Startup 优先级最高。全部任务和队列就绪后才允许驱动发布通知。
void startupTask(void *) {
  initializeStorage();
  storageHandle = startTask(storageTask, "Storage", 1, storageStack, storageTcb);
  if (!storageHandle) {
    configASSERT(false);
    for (;;) {}
  }
#if !COFLY_BUILD_HIL
  FlightTasks::initializeHardware();
  const auto sensors = detectedAuxiliarySensors();
  wire1Mutex = xSemaphoreCreateMutexStatic(&wire1MutexStorage);
  if (sensors.airspeed)
    airspeedSensorHandle = startTask(airspeedSensorTask, "AirspeedSensor", sensorPriority,
                                     airspeedSensorStack, airspeedSensorTcb, xTaskGetCurrentTaskHandle());
  if (!wire1Mutex || (sensors.airspeed && !airspeedSensorHandle)) {
    configASSERT(false);
    for (;;) {}
  }
  if (airspeedSensorHandle) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  FlightTasks::initializeFlight(mixedInput);
#endif

  // 准备服务线程。
  hmiHandle = startTask(hmiTask, "HMI", 2, hmiStack, hmiTcb);
#if COFLY_BUILD_HIL
  done = xEventGroupCreateStatic(&doneStorage);
  const TaskHandle_t session = startTask(runSession, "HIL", 3, sessionStack, sessionTcb);
  const bool servicesReady = session && done;
#else
  parameterHandle = startTask(parameterTask, "Parameters", 2, parameterStack, parameterTcb);
  telemetryHandle = startTask(telemetryTask, "Telemetry", 2, telemetryStack, telemetryTcb);
  if (sensors.rotate)
    rotateHandle = startTask(rotateTask, "Rotate", sensorPriority, rotateStack, rotateTcb);
#if USE_GPS_M8N
  gpsHandle = startTask(gpsTask, "GPS", sensorPriority, gpsStack, gpsTcb);
  const bool gpsReady = gpsHandle != nullptr;
#else
  const bool gpsReady = true;
#endif
  loggerHandle = startTask(loggerTask, "Logger", 3, loggerStack, loggerTcb);
  const bool servicesReady = gpsReady && parameterHandle && telemetryHandle && loggerHandle &&
      (!sensors.rotate || rotateHandle);
#endif

  // 实飞只在主机创建接收机和模式管理线程。HIL 在创建线程后才选择飞机身份。
  const bool needsRadio = COFLY_BUILD_HIL || aircraftId() == 1;
  if (needsRadio) {
    radioHandle = startTask(radioTask, "Radio", radioPriority, radioStack, radioTcb);
    // 保留 FlightMgr 的历史内核名，追踪查看器显示为 Flight Mode Manager。
    flightModeManagerHandle = startTask(flightModeManagerTask, "FlightMgr", radioPriority,
                                        flightModeManagerStack, flightModeManagerTcb);
  }

  // 创建顺序会影响同优先级任务首次运行的先后。
  linksHandle = startTask(linkTask, "Links", flightPriority, linksStack, linksTcb);
  imuSensorHandle = startTask(imuSensorTask, "IMUSensor", flightPriority, imuSensorStack, imuSensorTcb);
  imuBasedControlHandle = startTask(imuBasedControlTask, "ImuBasedControl", flightPriority,
                                    imuBasedControlStack, imuBasedControlTcb);
  airspeedBasedControlHandle = startTask(airspeedBasedControlTask, "AirspeedBasedControl",
                                         airspeedBasedControlPriority, airspeedBasedControlStack,
                                         airspeedBasedControlTcb);
  mixerHandle = startTask(mixerTask, "Mixer", flightPriority, mixerStack, mixerTcb);

  if (!servicesReady || !hmiHandle || (needsRadio && (!radioHandle || !flightModeManagerHandle)) ||
      !linksHandle || !imuSensorHandle || !imuBasedControlHandle ||
      !airspeedBasedControlHandle || !mixerHandle) {
    configASSERT(false);
    for (;;) {} // Keep the locked outputs and never release a partial set of workers.
  }
#if !COFLY_BUILD_HIL
  // 所有句柄有效后才允许驱动发通知。各接收线程启动时先清理积压输入。
  FrameRx::enableNotifications();
  if (airspeedSensorHandle) xTaskNotifyGive(airspeedSensorHandle);
#endif
  vTaskDelete(nullptr); // The idle task reclaims the one-shot startup stack.
}
} // namespace

// 对外接口。调用方只提交操作或样本，无需持有队列、信号量或任务句柄。
void wakeStorage() {
  if (storageWakeSignal) xSemaphoreGive(storageWakeSignal);
}

bool runStorageOperation(StorageOperation operation, void *context) {
  // A nested operation such as OPEN -> flushLogger must not wait on itself.
  if (xTaskGetCurrentTaskHandle() == storageOwner.load()) return operation(context);
  StaticSemaphore_t completion;
  StorageRequest request{operation, context, false, xSemaphoreCreateBinaryStatic(&completion)};
  StorageRequest *pointer = &request;
  if (xQueueSend(requestQueue, &pointer, portMAX_DELAY) != pdPASS) return false;
  wakeStorage();
  xSemaphoreTake(request.done, portMAX_DELAY);
  return request.result;
}

bool queueLogSample(const FlightServiceSample &sample) {
  if (xQueueSend(logQueue, &sample, 0) != pdTRUE) return false;
  xSemaphoreGive(storageWakeSignal);
  return true;
}

bool takeLogSample(FlightServiceSample &sample) {
  return xQueueReceive(logQueue, &sample, 0) == pdTRUE;
}

#if COFLY_BUILD_HIL
bool Hil::dispatch(Hil::Job job) {
  TaskHandle_t worker = linksHandle;
  if (job == Job::Prepare || job == Job::Publish) worker = imuSensorHandle;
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
  if (air) ControlSnapshots::publishAirspeed(*air);
  dispatchControl(work);
  return waitForWork(work);
}
#else

Wire1Lock::Wire1Lock() {
  while (xSemaphoreTake(wire1Mutex, portMAX_DELAY) != pdTRUE) {}
}
Wire1Lock::~Wire1Lock() { xSemaphoreGive(wire1Mutex); }

void notifyLinks() { xTaskNotifyGive(linksHandle); }
void notifyControllers(uint32_t work) { dispatchControl(work); }

static TaskHandle_t receiveTask(FrameRx::Source source) {
  using FrameRx::Source;
#if USE_GPS_M8N
  if (source == Source::Gps) return gpsHandle;
#endif
  return source == Source::Radio ? radioHandle :
      source == Source::Can ? linksHandle : telemetryHandle;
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
    airspeedSensorHandle ? uxTaskGetStackHighWaterMark(airspeedSensorHandle) : 0u,
    rotateHandle ? uxTaskGetStackHighWaterMark(rotateHandle) : 0u,
    uxTaskGetStackHighWaterMark(hmiHandle),
    uxTaskGetStackHighWaterMark(linksHandle),
    uxTaskGetStackHighWaterMark(imuSensorHandle),
    uxTaskGetStackHighWaterMark(imuBasedControlHandle),
    uxTaskGetStackHighWaterMark(airspeedBasedControlHandle),
    uxTaskGetStackHighWaterMark(mixerHandle),
    radioHandle ? uxTaskGetStackHighWaterMark(radioHandle) : 0u,
    flightModeManagerHandle ? uxTaskGetStackHighWaterMark(flightModeManagerHandle) : 0u,
    uxTaskGetStackHighWaterMark(telemetryHandle),
    uxTaskGetStackHighWaterMark(loggerHandle),
#if USE_GPS_M8N
    uxTaskGetStackHighWaterMark(gpsHandle)
#else
    0
#endif
  };
}

#endif

ImuPipelineStats imuPipelineStats() {
  SharedStateGuard guard;
  return stats;
}

void startFlightScheduler() {
  const BaseType_t created = xTaskCreate(startupTask, "Startup", 3072, nullptr, startupPriority, nullptr);
  configASSERT(created == pdPASS);
  if (created == pdPASS) vTaskStartScheduler();
  for (;;) {} // Stay here if startup task creation or scheduler startup fails.
}
