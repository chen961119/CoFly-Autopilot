#pragma once
#include <stdint.h>

enum class LoggerStatus { NoCard, Checking, Recording, Paused, Error };

// 参数和文件浏览只依赖挂载状态。日志编号在表头校验通过后显示。
void initializeLogger();
bool loggerSdReady();
LoggerStatus loggerStatus();
void flushLogger();
unsigned int loggerFileNumber();
// Nonzero only after an unrecoverable failure of this boot's log.
uint16_t failedLogNumber();
// Logger 每 20 ms 采集一份快照供数传、诊断和 Storage 使用。
struct ControlSample;
void sampleFlightServices(const ControlSample &mixed);
uint32_t droppedFlightLogSamples();
uint32_t flightLogWriteFailures();
