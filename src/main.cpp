#include "config/hil_config.h"
#include "config/aircraft_config.h"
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
#include "parameters/parameter_service.h"
#include "radio_comm/radio_comm.h"
#include "parameters/radio_tuning.h"
#include "sensors/sensor_processing.h"
#include "sensors/sensor_calibration.h"
#include "telemetry/telemetry.h"
#include <Arduino.h>

#include "system/rtos_sync.h"
#include "system/device_reboot.h"
#include "system/flight_tasks.h"
#include <queue.h>
#if COFLY_BUILD_HIL
#include <event_groups.h>
#include "hil/hil_entry.h"
#include "hil/hil_runtime.h"
#endif

namespace {
constexpr TickType_t auxiliaryPeriod = pdMS_TO_TICKS(2);
constexpr TickType_t imuPeriod = pdMS_TO_TICKS(2);
static_assert(configTICK_RATE_HZ == 1000 && auxiliaryPeriod == 2, "CoFly requires a 1 kHz tick");
constexpr TickType_t sensorPeriod = pdMS_TO_TICKS(2);
constexpr UBaseType_t mixerPriority = 5, controllerPriority = 6, linkPriority = 7, imuPriority = 8;
constexpr UBaseType_t startupPriority = imuPriority + 1;
static_assert(configMAX_PRIORITIES > startupPriority, "Startup must outrank all flight tasks");
static_assert(configUSE_PREEMPTION == 1 && configUSE_TASK_NOTIFICATIONS == 1, "Data-driven tasks");
static_assert(configTICK_RATE_HZ == imuPeriod * 500, "Reconfigure INDI filters for other IMU periods");

// Depths in StackType_t words. Only the IMU task needs a full FIFO batch.
DMAMEM StackType_t mixerStack[2048], linksStack[1536];
DMAMEM StackType_t imuStack[2048], pitchStack[1024], yawStack[768], rollStack[768];
DMAMEM StackType_t equivalentRollStack[1280], airspeedStack[768];
#if COFLY_BUILD_HIL
DMAMEM StackType_t sessionStack[6144];
StaticTask_t sessionTcb;
StaticEventGroup_t doneStorage;
EventGroupHandle_t done;
constexpr EventBits_t ioDone = 1u << 5, workFailed = 1u << 6;
#else
DMAMEM StackType_t parameterStack[3072], storageStack[3072], auxiliaryStack[1536];
StaticTask_t auxiliaryTcb, parameterTcb, storageTcb;
TaskHandle_t auxiliaryHandle, parameterHandle, storageHandle;
#endif
StaticTask_t mixerTcb, linksTcb;
StaticTask_t imuTcb, pitchTcb, yawTcb, rollTcb, equivalentRollTcb, airspeedTcb;
TaskHandle_t mixerHandle, linksHandle;
TaskHandle_t imuHandle, pitchHandle, yawHandle, rollHandle, equivalentRollHandle, airspeedHandle;

StaticQueue_t airControl;
DMAMEM uint8_t airStorage[sizeof(AirspeedSample)];
QueueHandle_t airQueue;
ImuPipelineStats stats{};

void notifyControllers(uint32_t work) {
  if (work & ControlWork::Pitch) xTaskNotifyGive(pitchHandle);
  if (work & ControlWork::LocalRoll) xTaskNotifyGive(rollHandle);
  if (work & ControlWork::Yaw) xTaskNotifyGive(yawHandle);
  if (work & ControlWork::EquivalentRoll) xTaskNotifyGive(equivalentRollHandle);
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

void waitForSimulationJobs() {
  for (;;) {
    uint32_t job;
    if (xTaskNotifyWait(0, UINT32_MAX, &job, portMAX_DELAY) == pdTRUE)
      completeWork(ioDone, Hil::execute(static_cast<Hil::Job>(job)));
  }
}
void imuTask(void *) { waitForSimulationJobs(); }
void mixerTask(void *) { waitForSimulationJobs(); }
void linkTask(void *) { waitForSimulationJobs(); }
#else
constexpr TickType_t mixerPeriod = pdMS_TO_TICKS(MixerPeriodUs / 1000u);
static_assert(mixerPeriod == 1 && MixerPeriodUs == 1000, "Mixer requires a 1 ms tick");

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
      latchRadioInput();
      const uint32_t work = publishImuWork(batch.readCycles, batch.sampleUs);
      stats.sampleUs = batch.sampleUs;
      stats.publishUs = micros();
      ++stats.publications;
      if (publishLocalImuState()) xTaskNotifyGive(linksHandle);
      notifyControllers(work);
    }
    pollSensorCalibration(true);
    stats.imuMissed += skipElapsedReleases(release, imuPeriod);
    xTaskDelayUntil(&release, imuPeriod);
  }
}

void mixerTask(void *) {
  TickType_t release = xTaskGetTickCount() - mixerPeriod;
  for (;;) {
    // Keep the release grid fixed even if a lock request wakes us early.
    // A stalled task skips elapsed ticks instead of replaying stale mixes.
    const TickType_t elapsed = xTaskGetTickCount() - release;
    if (elapsed < mixerPeriod) {
      if (ulTaskNotifyTake(pdTRUE, mixerPeriod - elapsed) && isFlightLocked()) {
        commandSafeActuatorPositions();
        acknowledgeCalibrationLock();
      }
      continue;
    }
    const TickType_t periods = elapsed / mixerPeriod;
    release += periods * mixerPeriod;

    const uint32_t start = ARM_DWT_CYCCNT;
    latchAuxiliarySensors();
    ControlSample input;
    const bool enabled = controlEnabled();
    if (!mixAndMapControls(input, enabled)) {
      // Before the first sample or with disabled controls, keep trim applied.
      if (!enabled && !isFlightLocked()) setFlightLocked(true);
      commandSafeActuatorPositions();
      acknowledgeCalibrationLock();
      continue;
    }
    updateFlightClock();
    applyActuatorCommands();
    const uint32_t cyclesPerUs = F_CPU_ACTUAL / 1000000u;
    const uint32_t imuToPwm = (ARM_DWT_CYCCNT - input.readCycles) / cyclesPerUs;
    acknowledgeCalibrationLock();
    if (aircraftId() == 1 && !aircraftIsSingle() && publishChildCommands(input.revision))
      xTaskNotifyGive(linksHandle);
    captureFlightServices(&input.imu);
    finishFlightCycle(imuToPwm, (ARM_DWT_CYCCNT - start) / cyclesPerUs, periods - 1u);
  }
}

void linkTask(void *) {
  TickType_t release = xTaskGetTickCount() - sensorPeriod;
  AircraftPeerState peers;
  for (;;) {
    const bool collect = skipElapsedReleases(release, sensorPeriod) != 0;
    const uint8_t sides = pollFlightLinks(collect, peers);
    if (sides && publishPeerSamples(sides, peers)) xTaskNotifyGive(equivalentRollHandle);
    // TX is driven by notifications. The timeout only services RX and
    // pending UART backpressure, never generates a new command.
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1));
  }
}

void auxiliaryTask(void *) {
  TickType_t release = xTaskGetTickCount();
  for (;;) {
    getRotateSensor1();
    AirspeedSample air;
    const bool newAir = getairspeed(air);
    getbarodata();
    Strain_read_all();
    pollSensorCalibration(false);
    publishAuxiliarySensors();
    if (newAir && aircraftId() == 1) xQueueOverwrite(airQueue, &air);
    ProcessButtonState();
    serviceDisplayTransfer();
    displayAttitude();
    skipElapsedReleases(release, auxiliaryPeriod);
    xTaskDelayUntil(&release, auxiliaryPeriod);
  }
}

void storageTask(void *) {
  for (;;) serviceFlightLogger();
}

void parameterTask(void *) {
  for (;;) {
    // Tuning writes use the same parameter transaction state as USB and X6.
    if (aircraftConfigurationValid() && !parameterRebootRequired() && !deviceRebootPending())
      RadioTuning::update();
    else RadioTuning::clearActivity();
    serviceCalibrationParameters();
    pollParameterService();
    telemetry();
    runDebugPrints();
    vTaskDelay(1);
  }
}

#endif

// Same notification, snapshot consumption and controller for both firmwares.
template<bool (*process)(), uint32_t ImuPipelineStats::*updates, uint32_t bit>
void controllerTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const bool ok = process();
    if (ok) ++(stats.*updates);
#if COFLY_BUILD_HIL
    completeWork(bit, ok);
#endif
  }
}

void airspeedTask(void *) {
  AirspeedSample sample;
  for (;;) {
    if (xQueueReceive(airQueue, &sample, portMAX_DELAY) != pdPASS) continue;
#if !COFLY_BUILD_HIL
    if (!controlEnabled()) continue;
#endif
    const bool ok = processAirspeed(sample);
    if (ok) ++stats.airspeedUpdates;
#if COFLY_BUILD_HIL
    completeWork(ControlWork::Airspeed, ok);
#endif
  }
}

void startupTask(void *) {
#if !COFLY_BUILD_HIL
  // 建立串口链路，再初始化传感器、执行器和控制器。
  initializeFirmwareDebug();
  beginTelemetryLink();
  beginInteraircraftLinks();
  beginStrainSensorLink();

  initializeHumanInterface();
  initializeLogger();
  displayfilenum();
  initializeParameterService(loggerSdReady());
  while (!attachActuators()) delay(1000); // Retry only on FlexPWM initialization failure.
  initializeCommandLinks();
  initializeSensorLinks();
  initializeAirDataBus();
  loadRotateSensorOffset();
  initializeRotateSensor();
  loadImuCalibration();
  displayAircraftIdentity();
  radioSetup();
  commandSafeActuatorPositions();
  while (!Imu::initialize()) {
    USBSerial.println("IMU initialization failed, retrying");
    delay(1000);
  }
  USBSerial.printf("%s initialized\n", Imu::name);
  calibrateAirspeedSensor();
  initializeInitialAttitude();
  initializeInitialControlMode();
  initializeControlFilters();
  publishAuxiliarySensors();
  latchAuxiliarySensors();
  startFlightStorage();
#endif

  // Startup outranks every worker until it deletes itself. Keep scheduling enabled.
  airQueue = xQueueCreateStatic(1, sizeof(AirspeedSample), airStorage, &airControl);
#if COFLY_BUILD_HIL
  done = xEventGroupCreateStatic(&doneStorage);
  const TaskHandle_t session = xTaskCreateStatic(runSession, "HIL", 6144, nullptr, 3, sessionStack, &sessionTcb);
  const bool servicesReady = session && done;
#else
  storageHandle = xTaskCreateStatic(storageTask, "Storage",
      3072, nullptr, 1, storageStack, &storageTcb);
  parameterHandle = xTaskCreateStatic(parameterTask, "Parameters",
      3072, nullptr, 2, parameterStack, &parameterTcb);
  auxiliaryHandle = xTaskCreateStatic(auxiliaryTask, "Aux",
      1536, nullptr, 3, auxiliaryStack, &auxiliaryTcb);
  const bool servicesReady = storageHandle && parameterHandle && auxiliaryHandle;
#endif
  linksHandle = xTaskCreateStatic(linkTask, "Links",
      1536, nullptr, linkPriority, linksStack, &linksTcb);
  imuHandle = xTaskCreateStatic(imuTask, "IMU",
      2048, nullptr, imuPriority, imuStack, &imuTcb);
  pitchHandle = xTaskCreateStatic(controllerTask<processPitch, &ImuPipelineStats::pitchUpdates, ControlWork::Pitch>, "Pitch",
      1024, nullptr, controllerPriority, pitchStack, &pitchTcb);
  yawHandle = xTaskCreateStatic(controllerTask<processYaw, &ImuPipelineStats::yawUpdates, ControlWork::Yaw>, "Yaw",
      768, nullptr, controllerPriority, yawStack, &yawTcb);
  rollHandle = xTaskCreateStatic(controllerTask<processLocalRoll, &ImuPipelineStats::rollUpdates, ControlWork::LocalRoll>, "LocalRoll",
      768, nullptr, controllerPriority, rollStack, &rollTcb);
  equivalentRollHandle = xTaskCreateStatic(controllerTask<processEquivalentRoll, &ImuPipelineStats::equivalentRollUpdates, ControlWork::EquivalentRoll>, "EqRoll",
      1280, nullptr, controllerPriority, equivalentRollStack, &equivalentRollTcb);
  airspeedHandle = xTaskCreateStatic(airspeedTask, "Airspeed",
      768, nullptr, controllerPriority, airspeedStack, &airspeedTcb);
  mixerHandle = xTaskCreateStatic(mixerTask, "Mixer",
      2048, nullptr, mixerPriority, mixerStack, &mixerTcb);
  if (!servicesReady || !linksHandle || !airQueue ||
      !imuHandle || !pitchHandle || !yawHandle || !rollHandle || !equivalentRollHandle ||
      !airspeedHandle || !mixerHandle) {
    configASSERT(false);
    for (;;) {} // Keep the locked outputs and never release a partial set of workers.
  }
  vTaskDelete(nullptr); // The idle task reclaims the one-shot startup stack.
}
} // namespace

#if COFLY_BUILD_HIL
bool Hil::dispatch(Hil::Job job) {
  TaskHandle_t worker = linksHandle;
  if (job == Job::Prepare || job == Job::Publish) worker = imuHandle;
  if (job == Job::Mix) worker = mixerHandle;
  if (xTaskNotify(worker, static_cast<uint32_t>(job), eSetValueWithoutOverwrite) != pdPASS)
    return false;
  return waitForWork(ioDone);
}

bool Hil::dispatchControllers(uint32_t work, const AirspeedSample *air) {
  if (air && xQueueOverwrite(airQueue, air) != pdPASS) return false;
  notifyControllers(work);
  return waitForWork(work);
}
#else
void requestLockedOutput() {
  if (mixerHandle) xTaskNotifyGive(mixerHandle);
}

FlightStackMargins flightStackMargins() {
  return {
    uxTaskGetStackHighWaterMark(storageHandle),
    uxTaskGetStackHighWaterMark(parameterHandle),
    uxTaskGetStackHighWaterMark(auxiliaryHandle),
    uxTaskGetStackHighWaterMark(linksHandle),
    uxTaskGetStackHighWaterMark(imuHandle),
    uxTaskGetStackHighWaterMark(pitchHandle),
    uxTaskGetStackHighWaterMark(yawHandle),
    uxTaskGetStackHighWaterMark(rollHandle),
    uxTaskGetStackHighWaterMark(equivalentRollHandle),
    uxTaskGetStackHighWaterMark(airspeedHandle),
    uxTaskGetStackHighWaterMark(mixerHandle)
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
