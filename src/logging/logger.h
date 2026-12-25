#pragma once
#include <stdint.h>

enum class LoggerStatus { NoCard, Checking, Recording, Paused, Error };

// 参数和文件浏览只依赖挂载状态。日志编号在表头校验通过后显示。
void initializeLogger();
bool loggerSdReady();
LoggerStatus loggerStatus();
void flushLogger();
unsigned int loggerFileNumber();
void startFlightStorage();
// Control producer and low-priority storage consumer, respectively.
struct ImuFeedback;
void captureFlightServices(const ImuFeedback *mixedImu);
void serviceFlightLogger();
uint32_t droppedFlightLogSamples();
uint32_t flightLogWriteFailures();
