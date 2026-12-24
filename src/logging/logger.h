#pragma once

enum class LoggerStatus { NoCard, Checking, Recording, Paused, Error };

// 参数和文件浏览只依赖挂载状态。日志编号在表头校验通过后显示。
void initializeLogger();
bool loggerSdReady();
LoggerStatus loggerStatus();
void flushLogger();
unsigned int loggerFileNumber();
// 所有飞机共用固定 CSV 字段及顺序，按日志频率记录本机状态。
void logFlightData();
